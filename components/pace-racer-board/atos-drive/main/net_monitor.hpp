#pragma once

// The network liveness watchdog's board side (D48): samples the three signals
// netwatch::Watch decides on, carries out its actions, and leaves a breadcrumb
// in RTC memory that the next boot reports.
//
//   rx_frames    a counting hook on the esp_eth input path: every frame the
//                W5500 driver hands to esp_netif passes through it. The same
//                hook holds the receive budget (netwatch::RxBudget): frames
//                over it are counted, dropped and reported as rx_shed.
//   tcpip_beats  a callback posted to lwIP's tcpip thread each tick.
//   link_ticks   AtosLink's tick count (atoslink::Counters::ticks).
//
// Counted beside them, for diagnosis only (nothing decides on these): frames
// addressed to this board's own MAC (rx_unicast), and frames lwIP handed to
// the driver that it took (tx_frames) or refused (tx_errors), through a
// counting wrapper on the netif's linkoutput. A board that still hears the
// LAN's broadcasts while its own transmit path or unicast filter is dead
// shows rx climbing with rx_unicast flat and tx_errors rising.
//
// W5500 register snapshot: once at start, at the first ARP probe of a silence,
// and before a driver restart or a reboot (which carries it in the
// breadcrumb). 20 one-byte reads through the driver's own register access
// (ETH_CMD_READ_PHY_REG, which on a WIZnet MAC reads any chip register under
// the driver's SPI lock). It tells a chip that lost its registers from one
// that is configured and deaf.
//
// Runs on its own task, not on AtosLink's: the link task is one of the things
// it watches. The driver restart runs on a short-lived thread, because
// esp_eth_stop() needs the SPI bus and a wedged W5500 path may never give it
// back; the watch reboots when its grace runs out either way. A restart only
// re-opens socket 0 and sets its interrupt mask: the mode register, MAC
// address and buffer sizes are written once, in the driver's init, so a W5500
// that lost its registers is not brought back by it (the snapshot taken first
// shows that case) and the reboot that follows is the recovery.
//
// The breadcrumb (RTC_NOINIT, survives esp_restart and panics, not power-on)
// says which signal froze, with the counters, heap and RTPS state at the time.
// It is logged at the next boot and reported in INFO / PACE? as
// "last_net_reset" for that whole boot. Its streak counts silence reboots in
// a row and clears once the network has been healthy for kStreakClearMs.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include <esp_attr.h>
#include <esp_eth_driver.h>
#include <esp_heap_caps.h>
#include <esp_netif.h>
#include <esp_netif_net_stack.h>
#include <esp_pthread.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "lwip/dhcp.h"
#include "lwip/etharp.h"
#include "lwip/netif.h"
#include "lwip/tcpip.h"

#include "health.hpp"
#include "logger.hpp"
#include "net_watch.hpp"
#include "task.hpp"

namespace netmon {

/// What a watchdog reboot leaves for the next boot. Plain data in RTC slow
/// memory; valid only when magic and check match.
struct Breadcrumb {
  uint32_t magic;
  uint32_t streak;       ///< silence reboots in a row (this one included)
  uint32_t cause;        ///< netwatch::Cause
  uint32_t uptime_s;     ///< at the reboot
  uint32_t rx_frames;    ///< frames received this boot
  uint32_t rx_silent_ms; ///< receive silence at the reboot
  uint32_t tcpip_beats;
  uint32_t link_ticks;
  uint32_t eth_restarts;
  uint32_t probes;
  uint32_t heap_free; ///< internal heap
  uint32_t heap_min;
  uint32_t heap_largest;
  uint32_t rtps_restarts;
  uint32_t rtps_rebuilds;
  uint32_t rx_unicast;     ///< frames addressed to this board this boot
  uint32_t tx_frames;      ///< frames the driver took
  uint32_t tx_errors;      ///< frames the driver refused
  health::W5500Regs w5500; ///< the chip's registers just before the reboot
  uint32_t check;

  // "NET2": the layout above. A crumb left by an image with another layout
  // ("NETW", fw <= 0.4.15) does not validate and is dropped.
  static constexpr uint32_t kMagic = 0x4E455432;
  uint32_t sum() const {
    const auto *w = reinterpret_cast<const uint32_t *>(this);
    uint32_t s = 0x9E3779B9u;
    for (size_t i = 0; i < offsetof(Breadcrumb, check) / 4; i++)
      s = (s ^ w[i]) * 16777619u;
    return s;
  }
  bool valid() const { return magic == kMagic && check == sum(); }
  void seal() {
    magic = kMagic;
    check = sum();
  }
};

// One translation unit (atos_drive.cpp) includes this header.
static RTC_NOINIT_ATTR Breadcrumb s_crumb;

class Monitor {
public:
  /// Healthy network (lease held, frames arriving) this long clears the streak.
  static constexpr uint32_t kStreakClearMs = 60000;
  static constexpr uint32_t kTickMs = 250;
  /// Stack of the short-lived thread that stops and starts the driver.
  static constexpr size_t kRestartStackBytes = 6144;

  struct Config {
    esp_eth_handle_t eth{nullptr};
    esp_netif_t *netif{nullptr};
    std::function<bool()> link_up;
    std::function<bool()> has_ip;
    std::function<bool()> drive_stopped;
    std::function<uint32_t()> link_ticks;
    std::function<uint32_t()> rtps_restarts;
    std::function<uint32_t()> rtps_rebuilds;
    espp::Logger *logger{nullptr};
    netwatch::Policy policy{};
  };

  explicit Monitor(Config cfg)
      : cfg_(std::move(cfg))
      , watch_(cfg_.policy) {
    // Take over what the last boot left, then clear it, so a later reset of
    // another kind does not report it again.
    const auto reason = esp_reset_reason();
    if (s_crumb.valid()) {
      // Every boot leaves a valid crumb carrying only the streak; one with a
      // cause was written by reboot() just before this reset.
      if (s_crumb.cause != (uint32_t)netwatch::Cause::NONE && reason == ESP_RST_SW) {
        last_ = s_crumb;
        have_last_ = true;
      }
      streak_ = reason == ESP_RST_SW ? s_crumb.streak : 0;
    }
    s_crumb = {};
    s_crumb.streak = streak_;
    s_crumb.seal(); // a valid, empty crumb: only the streak carries over
  }
  ~Monitor() = default;
  Monitor(const Monitor &) = delete;
  Monitor &operator=(const Monitor &) = delete;

  /// Hook the input path and start the task. Call once the BSP's ethernet is
  /// up (the netif glue is attached in init_ethernet).
  bool start() {
    if (!cfg_.eth || !cfg_.netif)
      return false;
    esp_eth_ioctl(cfg_.eth, ETH_CMD_G_MAC_ADDR, s_mac);
    if (esp_eth_update_input_path(cfg_.eth, &Monitor::count_input, cfg_.netif) != ESP_OK)
      return false;
    snapshot(health::kAtStart);
    if (have_last_ && cfg_.logger)
      cfg_.logger->warn("netwd: the last reset was this watchdog's: {} | w5500 {}", last_json(),
                        w5500_json(last_.w5500));
    task_ = espp::Task::make_unique(espp::Task::Config{
        .callback = [this](std::mutex &m, std::condition_variable &cv) { return tick(m, cv); },
        // 6 KB: the register snapshot and its JSON run on this task now, on
        // top of the restart and reboot log lines, which have never run on a
        // wheel (measured peak before them 1.5 KB of 4 KB, #31). PACE?stacks
        // reports what stays unused.
        .task_config = {.name = "netwd", .stack_size_bytes = 6144, .priority = 7, .core_id = -1},
        .log_level = espp::Logger::Verbosity::WARN,
    });
    task_->start();
    return true;
  }

  uint32_t rx_frames() const { return s_rx_frames.load(std::memory_order_relaxed); }
  uint32_t rx_unicast() const { return s_rx_unicast.load(std::memory_order_relaxed); }
  uint32_t rx_shed() const { return s_rx_shed.load(std::memory_order_relaxed); }
  uint32_t tx_frames() const { return s_tx_frames.load(std::memory_order_relaxed); }
  uint32_t tx_errors() const { return s_tx_errors.load(std::memory_order_relaxed); }
  uint32_t tcpip_beats() const { return s_tcpip_beats.load(std::memory_order_relaxed); }
  /// The watchdog's current verdict (netwatch::Cause), for the flight recorder.
  uint8_t cause_code() const { return (uint8_t)cause_.load(); }

  /// The watchdog's part of the PACE?net reply (health.hpp).
  void fill(health::Net &n) const {
    n.link = cfg_.link_up ? cfg_.link_up() : false;
    n.lease = cfg_.has_ip ? cfg_.has_ip() : false;
    n.rx = rx_frames();
    n.rx_unicast = rx_unicast();
    n.rx_shed = rx_shed();
    n.tx = tx_frames();
    n.tx_errors = tx_errors();
    n.silent_ms = silent_ms_.load();
    n.probes = probes_.load();
    n.eth_restarts = eth_restarts_.load();
    n.streak = streak_;
    n.cause = netwatch::cause_name(cause_.load());
    {
      std::lock_guard<std::mutex> lk(snap_mutex_);
      n.w5500 = snap_;
      n.w5500_age_s = (uint32_t)(esp_timer_get_time() / 1000000) - snap_s_;
    }
    n.have_last_reset = have_last_;
    n.last_reset_w5500 = last_.w5500;
  }

  /// "net":{...} and, after a watchdog reset, "last_net_reset":{...}, for the
  /// INFO and PACE? JSON.
  std::string info_json() const {
    std::string s = fmt::format(
        "\"net\":{{\"rx\":{},\"silent_ms\":{},\"probes\":{},\"eth_restarts\":{},\"streak\":{},"
        "\"rx_uni\":{},\"tx\":{},\"tx_err\":{}}}",
        rx_frames(), silent_ms_.load(), probes_.load(), eth_restarts_.load(), streak_, rx_unicast(),
        tx_frames(), tx_errors());
    if (have_last_)
      s += ",\"last_net_reset\":" + last_json();
    return s;
  }

  /// One line for the 'atos' console status.
  std::string status() const {
    return fmt::format("netwd rx={} uni={} tx={} tx_err={} silent={}ms probes={} eth_restarts={} "
                       "streak={} cause={}",
                       rx_frames(), rx_unicast(), tx_frames(), tx_errors(), silent_ms_.load(),
                       probes_.load(), eth_restarts_.load(), streak_,
                       netwatch::cause_name(cause_.load()));
  }

private:
  static esp_err_t count_input(esp_eth_handle_t, uint8_t *buffer, uint32_t length, void *priv) {
    s_rx_frames.fetch_add(1, std::memory_order_relaxed);
    if (length >= sizeof(s_mac) && std::memcmp(buffer, s_mac, sizeof(s_mac)) == 0)
      s_rx_unicast.fetch_add(1, std::memory_order_relaxed);
    // The receive budget (netwatch::RxBudget): a frame over it stops here.
    // Counted above all the same, so a flood is not silence to the watchdog.
    // The MIB's frames always go on (IPv4 by source address, offset 26; ARP by
    // sender address, offset 28): they carry MotorCommand. The buffer is the
    // driver's malloc and would be freed by the netif glue; here by us. Then
    // one tick asleep: this is the driver's receive task, whose loop does not
    // block while the chip holds another frame, and while it sleeps the W5500
    // buffers, and past 16 KB drops, what keeps arriving.
    bool from_mib = false;
    if (const uint32_t mib = s_mib_ip.load(std::memory_order_relaxed); mib != 0 && length >= 34) {
      const uint16_t type = (uint16_t)(buffer[12] << 8 | buffer[13]);
      const uint8_t *from = type == 0x0800 ? buffer + 26 : type == 0x0806 ? buffer + 28 : nullptr;
      from_mib = from && std::memcmp(from, &mib, sizeof(mib)) == 0;
    }
    if (!from_mib && !s_budget.take(pdTICKS_TO_MS(xTaskGetTickCount()))) {
      s_rx_shed.fetch_add(1, std::memory_order_relaxed);
      free(buffer);
      vTaskDelay(1);
      return ESP_OK;
    }
    return esp_netif_receive(static_cast<esp_netif_t *>(priv), buffer, length, nullptr);
  }

  /// On the tcpip thread, every tick: the heartbeat, and keep the transmit
  /// counter on the netif. lwIP sets linkoutput again each time the netif is
  /// added (first start, and after every driver stop/start), so this puts the
  /// wrapper back; all linkoutput calls are made on this same thread.
  static void beat(void *arg) {
    s_tcpip_beats.fetch_add(1, std::memory_order_relaxed);
    auto *n = static_cast<struct netif *>(arg);
    if (n && n->linkoutput && n->linkoutput != &Monitor::count_output) {
      s_linkoutput = n->linkoutput;
      n->linkoutput = &Monitor::count_output;
    }
    // The MIB's address for the receive budget: the DHCP server, the host
    // probe() asks first. None without DHCP state, and then every frame goes
    // through the budget.
    uint32_t mib = 0;
    if (n)
      if (const struct dhcp *d = netif_dhcp_data(n); d && !ip_addr_isany(&d->server_ip_addr))
        mib = ip_2_ip4(&d->server_ip_addr)->addr;
    s_mib_ip.store(mib, std::memory_order_relaxed);
  }

  static err_t count_output(struct netif *n, struct pbuf *p) {
    const err_t e = s_linkoutput ? s_linkoutput(n, p) : (err_t)ERR_IF;
    (e == ERR_OK ? s_tx_frames : s_tx_errors).fetch_add(1, std::memory_order_relaxed);
    return e;
  }

  /// One W5500 register, through the driver (its SPI lock, its bus).
  bool read_reg(uint16_t offset, uint8_t block, uint8_t &out) const {
    uint32_t v = 0;
    // The driver's register address: offset << 16 | block select << 3.
    esp_eth_phy_reg_rw_data_t rw{.reg_addr = ((uint32_t)offset << 16) | ((uint32_t)block << 3),
                                 .reg_value_p = &v};
    if (esp_eth_ioctl(cfg_.eth, ETH_CMD_READ_PHY_REG, &rw) != ESP_OK)
      return false;
    out = (uint8_t)v;
    return true;
  }

  /// Read the snapshot registers. Gives up after two failed reads, so a dead
  /// SPI bus costs two lock timeouts, not twenty.
  void snapshot(health::W5500When when) {
    constexpr uint8_t kCommon = 0x00, kSock0 = 0x01; // W5500 block select
    health::W5500Regs r{};
    r.when = when;
    uint8_t hi = 0, lo = 0;
    const auto rd = [&](uint16_t offset, uint8_t block, uint8_t &out) {
      if (r.read_errors < 2 && !read_reg(offset, block, out))
        r.read_errors++;
    };
    rd(0x0000, kCommon, r.mr);
    rd(0x002E, kCommon, r.phycfgr);
    rd(0x0039, kCommon, r.versionr);
    rd(0x0018, kCommon, r.simr);
    for (uint16_t i = 0; i < 6; i++)
      rd(0x0009 + i, kCommon, r.shar[i]);
    rd(0x0000, kSock0, r.s0_mr);
    rd(0x0003, kSock0, r.s0_sr);
    rd(0x0002, kSock0, r.s0_ir);
    rd(0x002C, kSock0, r.s0_imr);
    rd(0x001E, kSock0, r.s0_rxbuf_kb);
    rd(0x001F, kSock0, r.s0_txbuf_kb);
    rd(0x0026, kSock0, hi);
    rd(0x0027, kSock0, lo);
    r.s0_rx_rsr = (uint16_t)(hi << 8 | lo);
    rd(0x0020, kSock0, hi);
    rd(0x0021, kSock0, lo);
    r.s0_tx_fsr = (uint16_t)(hi << 8 | lo);
    std::lock_guard<std::mutex> lk(snap_mutex_);
    snap_ = r;
    snap_s_ = (uint32_t)(esp_timer_get_time() / 1000000);
  }

  /// On the tcpip thread: one ARP request to the DHCP server (the MIB), or to
  /// the gateway if there is no DHCP state. A live LAN answers it.
  static void probe(void *arg) {
    auto *n = static_cast<struct netif *>(arg);
    if (!n || !netif_is_up(n) || ip4_addr_isany_val(*netif_ip4_addr(n)))
      return;
    ip4_addr_t target{};
    if (const struct dhcp *d = netif_dhcp_data(n); d && !ip_addr_isany(&d->server_ip_addr))
      target = *ip_2_ip4(&d->server_ip_addr);
    else if (!ip4_addr_isany_val(*netif_ip4_gw(n)))
      target = *netif_ip4_gw(n);
    else
      return;
    etharp_request(n, &target);
  }

  bool tick(std::mutex &m, std::condition_variable &cv) {
    tcpip_try_callback(&Monitor::beat, esp_netif_get_netif_impl(cfg_.netif));
    const uint32_t now = (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now().time_since_epoch())
                             .count();
    const netwatch::Input in{
        .now_ms = now,
        .link_up = cfg_.link_up ? cfg_.link_up() : false,
        .has_ip = cfg_.has_ip ? cfg_.has_ip() : false,
        .rx_frames = rx_frames(),
        .tcpip_beats = tcpip_beats(),
        .link_ticks = cfg_.link_ticks ? cfg_.link_ticks() : 0,
        .drive_stopped = cfg_.drive_stopped ? cfg_.drive_stopped() : false,
        .streak = streak_,
    };
    const netwatch::Action a = watch_.step(in);
    // Shown only while judged (link and lease); reported raw on an action,
    // where after a driver restart there is no lease but the silence counts.
    const uint32_t raw_silent = watch_.rx_silent_ms(now);
    const uint32_t silent = in.link_up && in.has_ip ? raw_silent : 0;
    silent_ms_.store(silent);
    probes_.store(watch_.probes());
    eth_restarts_.store(watch_.eth_restarts());
    cause_.store(watch_.cause());

    // Healthy for a minute: the reboot streak is over.
    if (in.link_up && in.has_ip && silent < 2000) {
      if (healthy_since_ == 0)
        healthy_since_ = now ? now : 1;
      if (streak_ && now - healthy_since_ >= kStreakClearMs) {
        streak_ = 0;
        s_crumb = {};
        s_crumb.seal();
        log_warn("netwd: network healthy for {} s; reboot streak cleared", kStreakClearMs / 1000);
      }
    } else {
      healthy_since_ = 0;
    }

    if (restart_done_.exchange(false))
      log_warn("netwd: ethernet driver stop {} start {} (restart thread stack unused {} of {} B)",
               esp_err_to_name(stop_err_.load()), esp_err_to_name(start_err_.load()),
               restart_stack_unused_.load(), kRestartStackBytes);
    if (a != last_action_ && a == netwatch::Action::HELD_DRIVE)
      log_warn("netwd: {} for {} ms, but the drive is not stopped; waiting",
               netwatch::cause_name(watch_.cause()), raw_silent);
    last_action_ = a;

    switch (a) {
    case netwatch::Action::PROBE:
      // The first probe of a silence: what the chip looks like as it starts.
      if (raw_silent < watch_.policy().probe_after_ms + watch_.policy().probe_every_ms)
        snapshot(health::kAtProbe);
      if (void *impl = esp_netif_get_netif_impl(cfg_.netif))
        tcpip_try_callback(&Monitor::probe, impl);
      break;
    case netwatch::Action::RESTART_ETH:
      restart_eth(raw_silent);
      break;
    case netwatch::Action::REBOOT:
      reboot(in, raw_silent);
      break;
    default:
      break;
    }

    std::unique_lock<std::mutex> lk(m);
    cv.wait_for(lk, std::chrono::milliseconds(kTickMs));
    return false;
  }

  void restart_eth(uint32_t silent) {
    snapshot(health::kAtRestart);
    log_warn("netwd: no frame received for {} ms despite ARP probes; restarting the ethernet "
             "driver (#{}) | rx={} uni={} tx={} tx_err={} heap free {} largest {} | w5500 {}",
             silent, watch_.eth_restarts(), rx_frames(), rx_unicast(), tx_frames(), tx_errors(),
             heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL), w5500_json(snap_));
    if (restarting_.exchange(true))
      return; // the last restart is still stuck; the watch reboots on its own
    // The thread's stack comes from the heap, and a thread that cannot be
    // created ends in std::terminate (exceptions are off). Without room for
    // it, skip this step: the watch reboots when the grace runs out.
    if (heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) < kRestartStackBytes + 2048) {
      restarting_.store(false);
      log_warn("netwd: no {} B block for the restart thread; leaving the driver alone",
               kRestartStackBytes);
      return;
    }
    // esp_eth_stop()/esp_eth_start() go through the driver, the PHY
    // negotiation and an event post, with the driver's own logging: more
    // than the 3072 B a pthread gets by default (R10). The setting applies to
    // threads this task creates, and this is the only one.
    esp_pthread_cfg_t was{};
    const bool had_cfg = esp_pthread_get_cfg(&was) == ESP_OK;
    auto pcfg = esp_pthread_get_default_config();
    pcfg.stack_size = kRestartStackBytes;
    pcfg.thread_name = "eth_restart";
    esp_pthread_set_cfg(&pcfg);
    // No logging on this thread; the tick reports.
    std::thread([eth = cfg_.eth, this] {
      stop_err_.store(esp_eth_stop(eth));
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      start_err_.store(esp_eth_start(eth));
      restart_stack_unused_.store((int32_t)uxTaskGetStackHighWaterMark(nullptr));
      restarting_.store(false);
      restart_done_.store(true);
    }).detach();
    if (had_cfg) {
      esp_pthread_set_cfg(&was);
    } else {
      const auto def = esp_pthread_get_default_config();
      esp_pthread_set_cfg(&def);
    }
  }

  [[noreturn]] void reboot(const netwatch::Input &in, uint32_t silent) {
    const netwatch::Cause c = watch_.cause();
    Breadcrumb b{};
    b.streak = c == netwatch::Cause::RX_SILENT ? streak_ + 1 : streak_;
    b.cause = (uint32_t)c;
    b.uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);
    b.rx_frames = in.rx_frames;
    b.rx_silent_ms = silent;
    b.tcpip_beats = in.tcpip_beats;
    b.link_ticks = in.link_ticks;
    b.eth_restarts = watch_.eth_restarts();
    b.probes = watch_.probes();
    b.heap_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    b.heap_min = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    b.heap_largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    b.rtps_restarts = cfg_.rtps_restarts ? cfg_.rtps_restarts() : 0;
    b.rtps_rebuilds = cfg_.rtps_rebuilds ? cfg_.rtps_rebuilds() : 0;
    b.rx_unicast = rx_unicast();
    b.tx_frames = tx_frames();
    b.tx_errors = tx_errors();
    snapshot(health::kAtReboot);
    b.w5500 = snap_; // this task is the only writer of snap_
    b.seal();
    s_crumb = b;
    log_warn("netwd: {}; rebooting | {}", netwatch::cause_name(c), json(b));
    std::this_thread::sleep_for(std::chrono::milliseconds(300)); // let the line out
    esp_restart();
  }

  static std::string json(const Breadcrumb &b) {
    return fmt::format(
        "{{\"cause\":\"{}\",\"streak\":{},\"uptime_s\":{},\"rx\":{},\"silent_ms\":{},"
        "\"tcpip_beats\":{},\"link_ticks\":{},\"eth_restarts\":{},\"probes\":{},\"heap_free\":{},"
        "\"heap_min\":{},\"heap_largest\":{},\"rtps_restarts\":{},\"rtps_rebuilds\":{},"
        "\"rx_uni\":{},\"tx\":{},\"tx_err\":{}}}",
        netwatch::cause_name((netwatch::Cause)b.cause), b.streak, b.uptime_s, b.rx_frames,
        b.rx_silent_ms, b.tcpip_beats, b.link_ticks, b.eth_restarts, b.probes, b.heap_free,
        b.heap_min, b.heap_largest, b.rtps_restarts, b.rtps_rebuilds, b.rx_unicast, b.tx_frames,
        b.tx_errors);
  }
  std::string last_json() const { return json(last_); }
  static std::string w5500_json(const health::W5500Regs &r) {
    std::string s;
    health::append_w5500(s, r);
    return s;
  }

  template <typename... Args> void log_warn(std::string_view f, Args &&...args) {
    if (cfg_.logger)
      cfg_.logger->warn(f, std::forward<Args>(args)...);
  }

  static inline std::atomic<uint32_t> s_rx_frames{0};
  static inline std::atomic<uint32_t> s_rx_unicast{0};
  static inline std::atomic<uint32_t> s_tx_frames{0};
  static inline std::atomic<uint32_t> s_tx_errors{0};
  static inline std::atomic<uint32_t> s_tcpip_beats{0};
  static inline std::atomic<uint32_t> s_rx_shed{0}; ///< frames over the receive budget, dropped
  /// The MIB's IPv4 address as it is on the wire, 0 = not known; set on the
  /// tcpip thread, read by the driver's receive task.
  static inline std::atomic<uint32_t> s_mib_ip{0};
  static inline netwatch::RxBudget s_budget; ///< the driver's receive task only
  static inline uint8_t s_mac[6] =
      {}; ///< this board's ethernet MAC; set before the hook is installed
  static inline netif_linkoutput_fn s_linkoutput{nullptr}; ///< lwIP's own; tcpip thread only

  Config cfg_;
  netwatch::Watch watch_;
  std::unique_ptr<espp::Task> task_;
  Breadcrumb last_{};
  bool have_last_{false};
  uint32_t streak_{0};
  uint32_t healthy_since_{0};
  netwatch::Action last_action_{netwatch::Action::NONE};
  std::atomic<bool> restarting_{false}, restart_done_{false};
  std::atomic<esp_err_t> stop_err_{ESP_OK}, start_err_{ESP_OK};
  std::atomic<int32_t> restart_stack_unused_{-1};
  std::atomic<uint32_t> silent_ms_{0}, probes_{0}, eth_restarts_{0};
  std::atomic<netwatch::Cause> cause_{netwatch::Cause::NONE};
  mutable std::mutex snap_mutex_; ///< snap_ is written by this task, read by the responder's
  health::W5500Regs snap_{};
  uint32_t snap_s_{0}; ///< uptime when snap_ was taken
};

} // namespace netmon
