#pragma once

// DemoLink: the native-USB (WebUSB) side of the dyno demo, shared verbatim by
// the brake bench and the PACE RACER firmware.
//
// One espp::UsbDevice on the ESP32-S3's USB-OTG peripheral with two functions:
//
//   vendor / WebUSB  one framed byte stream (espp stream_frame), multiplexed
//                    by an espp::DispatcherWorker into modules:
//                      0    OTA          espp::OtaService   (firmware update, restart, rollback)
//                      3    telemetry    espp::Telemetry    (typed float channels, device timestamps)
//                      4    core dump    espp::CoreDumpService (crash report, core.elf, erase)
//                      0x10 console      text commands in, stdout mirrored out
//                      0x20 system       reset, info
//                      0xFF discovery    what the device serves (espp Device Hub)
//   CDC-ACM          the plain console for `screen` / the espp Web Serial tools:
//                    stdout is mirrored here and typed lines feed the same
//                    command handler.
//
// Because USB-OTG and USB-Serial/JTAG share the S3's one USB PHY, the ROM
// console and esptool's DTR/RTS reset are gone once this is up. Reflashing is
// OTA over the vendor stream (`idf.py ota-usb`, or the dashboard's Update
// button); a reset is the system module's RESET request. A panic writes a core
// dump to flash (there is no live console during a panic) and the next boot
// serves it over module 4.
//
// stdout is redirected to a tiny VFS device whose write() forwards each chunk
// to (a) the primary UART console if the build has one, (b) the CDC interface,
// and (c) a console-module LOG frame on the vendor stream. All three are
// best-effort and non-blocking: logging must never stall a control loop.

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <functional>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "esp_app_desc.h"
#include "esp_pthread.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_vfs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "hal/uart_ll.h"
#include "sdkconfig.h"

#include "coredump.hpp"
#include "coredump_service.hpp"
#include "dispatcher_worker.hpp"
#include "last_line.hpp"
#include "logger.hpp"
#include "ota.hpp"
#include "ota_service.hpp"
#include "stream_frame.hpp"
#include "telemetry.hpp"
#include "usb_device.hpp"

namespace demo {

/// Module ids beyond the espp defaults (0 OTA, 3 telemetry, 4 core dump, 0xFF discovery).
inline constexpr uint8_t kConsoleModule = 0x10;
inline constexpr uint8_t kSystemModule = 0x20;

/// Console module (0x10) message types.
inline constexpr uint8_t kConsoleLine = 0x01;   ///< host -> device: UTF-8 command line (no newline needed)
inline constexpr uint8_t kConsoleAck = 0x81;    ///< device -> host: line queued
inline constexpr uint8_t kConsoleLog = 0x82;    ///< device -> host: UTF-8 stdout chunk

/// System module (0x20) message types.
inline constexpr uint8_t kSystemReset = 0x01;   ///< host -> device: reboot (reply OK, then esp_restart)
inline constexpr uint8_t kSystemInfo = 0x02;    ///< host -> device: reply with a JSON info blob
inline constexpr uint8_t kSystemOk = 0x81;      ///< device -> host: reply to RESET ([u8 request type])
inline constexpr uint8_t kSystemInfoReply = 0x82; ///< device -> host: UTF-8 JSON

/// This boot's reset reason ("POWERON", "SW", "PANIC", "BROWNOUT", ...), as the USB and
/// ethernet INFO replies report it.
inline const char *reset_reason_name() {
  return espp::CoreDump::reset_reason_name(espp::CoreDump::reset_reason());
}

/// One link's OTA session, from the BEGIN that ran before_ota to its end. A
/// successful FINISH disarms it (the device restarts). Any other end runs
/// after_ota_abort once, so the app can bring back what before_ota took down:
/// an ABORT or a refused BEGIN/DATA/FINISH (the service no longer owns a
/// session after the frame), an RX overflow abort, the host going away
/// mid-session, or no OTA frame for kStallUs (the session is aborted first).
class OtaGuard {
public:
  static constexpr int64_t kStallUs = 15 * 1000 * 1000;

  /// The OTA module's frame handler, wrapped: runs before_ota on BEGIN.
  void handle(espp::OtaService &svc, const espp::stream_frame::Frame &f,
              const std::function<void()> &before_ota) {
    busy_.store(true);
    if (!f.is_reply() && f.type == 0x01 /* BEGIN */ && before_ota) {
      before_ota();
      finished_.store(false);
      armed_.store(true);
    }
    svc.handle(f);
    last_us_.store(esp_timer_get_time());
    busy_.store(false);
    if (!svc.owns_session())
      end();
  }
  /// OtaService::Config::on_update_finished.
  void finished() { finished_.store(true); }
  /// Periodic check (a link task): link_alive false = the host is gone.
  void poll(espp::OtaService &svc, bool link_alive) {
    if (!armed_.load() || finished_.load() || busy_.load())
      return;
    const bool stalled = esp_timer_get_time() - last_us_.load() > kStallUs;
    if (svc.owns_session() && link_alive && !stalled)
      return;
    if (svc.owns_session())
      svc.on_rx_overflow(); // the service's own abort (ota_.abort + ERROR reply)
    end();
  }
  void set_after_abort(std::function<void()> fn) { after_abort_ = std::move(fn); }

private:
  void end() {
    if (finished_.load() || !armed_.exchange(false))
      return;
    if (after_abort_)
      after_abort_();
  }
  std::atomic<bool> armed_{false}, finished_{false}, busy_{false};
  std::atomic<int64_t> last_us_{0};
  std::function<void()> after_abort_;
};

/// A detached std::thread with a FreeRTOS task name of its own.
///
/// ESP-IDF's pthread layer keeps the calling thread's last esp_pthread_set_cfg()
/// and gives it to every thread that caller creates afterwards, name included.
/// espp::Task::start() sets it, so a bare std::thread made after a Task was
/// started is a second task with that Task's name: the ethernet link's
/// self-confirm thread was a second "eth_link". PACE?stacks looked tasks up by
/// name, got that one, and read its stack mark after it had ended (the
/// drive_left panic of 2026-12-03 08:07). Stack size, priority and core stay
/// what the thread would have had; only the name differs, and the caller's
/// configuration is put back.
template <typename F> inline void detach_named_thread(const char *name, F &&fn) {
  esp_pthread_cfg_t was{};
  const bool had_cfg = esp_pthread_get_cfg(&was) == ESP_OK;
  esp_pthread_cfg_t cfg = had_cfg ? was : esp_pthread_get_default_config();
  cfg.thread_name = name;
  esp_pthread_set_cfg(&cfg);
  std::thread(std::forward<F>(fn)).detach();
  if (had_cfg) {
    esp_pthread_set_cfg(&was);
  } else {
    const auto def = esp_pthread_get_default_config();
    esp_pthread_set_cfg(&def);
  }
}

class DemoLink {
public:
  struct Config {
    std::string product;                 ///< USB product string; the dashboard routes on it.
    std::string serial{"000000000001"};  ///< USB serial string.
    uint16_t pid{0x0d32};                ///< USB PID (VID stays 0x1209, the espp default).
    std::vector<std::string> channels;   ///< Telemetry channel names, in emit() order.
    /// Called (on the USB worker task) right before an OTA session begins, so the
    /// application can put the plant in a safe state: flash writes disable the
    /// cache, which stalls anything running from flash for milliseconds at a time.
    std::function<void()> before_ota{nullptr};
    /// Called when a session before_ota began ends without a successful FINISH
    /// (see OtaGuard): bring back what before_ota took down.
    std::function<void()> after_ota_abort{nullptr};
    /// Seconds after boot at which a PENDING_VERIFY image confirms itself if no
    /// host has done so. 0 disables self-confirmation (pure host-driven rollback).
    /// A board that is only reachable over ethernet must leave this at 0 and let
    /// EthLink confirm once the network is actually up (see eth_link.hpp).
    uint32_t self_verify_after_s{30};
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::INFO};
  };

  explicit DemoLink(const Config &cfg)
      : cfg_(cfg)
      , logger_({.tag = "DemoLink", .level = cfg.log_level})
      , usb_(make_usb_config(cfg))
      , ota_({.reject_same_version = false, .log_level = espp::Logger::Verbosity::INFO})
      , ota_service_(ota_, {.send = [this](std::span<const uint8_t> f) { usb_.write_vendor(f); },
                            .on_update_finished = [this]() { ota_guard_.finished(); },
                            .log_level = espp::Logger::Verbosity::INFO})
      , core_dump_({.log_level = espp::Logger::Verbosity::WARN})
      , coredump_service_(core_dump_,
                          {.send = [this](std::span<const uint8_t> f) { usb_.write_vendor(f); }})
      , telemetry_({.channels = cfg.channels,
                    .send = [this](std::span<const uint8_t> f) { send_best_effort(f); },
                    // Quiet until a host asks (SET_STREAM): the espp_ota CLI reads
                    // the vendor endpoint expecting only its own replies, and an
                    // unsolicited sample stream overflows it. The dashboard turns
                    // streaming on when it connects and off when it leaves.
                    .stream_on_start = false,
                    .period_ms = 20})
      , link_({.send = [this](std::span<const uint8_t> f) { usb_.write_vendor(f); },
               .on_overflow = [this]() { ota_service_.on_rx_overflow(); },
               .task_config = {.name = "usb_rx", .stack_size_bytes = 8192}}) {
    ota_guard_.set_after_abort(cfg.after_ota_abort);
    s_instance = this;
  }

  ~DemoLink() { s_instance = nullptr; }

  /// Whether a print waits for the UART (true, the default: every byte gets
  /// out, at 87 us each at 115200 baud) or puts what fits into the UART's
  /// FIFO and drops the rest (false). The USB and ethernet sinks are not
  /// affected. See motor::kQuietConsole.
  static void uart_wait(bool wait) { s_uart_wait.store(wait, std::memory_order_relaxed); }
  static bool uart_waits() { return s_uart_wait.load(std::memory_order_relaxed); }
  /// Bytes not sent to the UART because its FIFO was full.
  static uint32_t uart_dropped() { return s_uart_dropped.load(std::memory_order_relaxed); }

  DemoLink(const DemoLink &) = delete;
  DemoLink &operator=(const DemoLink &) = delete;

  /// Bring the USB device up, route stdout, register every module. Returns
  /// false (with ec) if the USB device could not initialize; the console
  /// then stays wherever the build put it.
  bool start(std::error_code &ec) {
    // OTA (module 0): wrap the service so the application's before_ota runs
    // on BEGIN. The service still owns the whole session state machine.
    link_.register_module(
        ota_service_.module_id(),
        [this](const espp::stream_frame::Frame &f) {
          if (!f.is_reply() && f.type == 0x01 /* BEGIN */ && cfg_.before_ota)
            logger_.warn("OTA begin: putting the plant in a safe state");
          ota_guard_.handle(ota_service_, f, cfg_.before_ota);
        },
        ota_service_.module_info());
    link_.register_module(telemetry_);
    link_.register_module(coredump_service_);
    link_.register_module(
        kConsoleModule, [this](const espp::stream_frame::Frame &f) { handle_console(f); },
        {.name = "Console", .app = "", .description = "Text commands in, stdout out", .protocol = ""});
    link_.register_module(
        kSystemModule, [this](const espp::stream_frame::Frame &f) { handle_system(f); },
        {.name = "System", .app = "", .description = "Reset and device info", .protocol = ""});
    link_.serve_discovery(cfg_.product, ota_.running_app_description().version);

    usb_.set_vendor_receive_callback([this](std::span<const uint8_t> d) { link_.push(d); });
    usb_.set_cdc_receive_callback([this](std::span<const uint8_t> d) {
      // A terminal types characters; feed them straight into the line queue.
      push_bytes(std::string_view(reinterpret_cast<const char *>(d.data()), d.size()));
    });

    if (!usb_.initialize(ec)) {
      logger_.error("USB device failed to initialize: {}", ec.message());
      return false;
    }
    route_stdout();

    const auto app = ota_.running_app_description();
    logger_.info("USB up as '{}' | fw {} {} ({} {}) on {}{}", cfg_.product, app.project_name,
                 app.version, app.date, app.time, ota_.running_partition_label(),
                 ota_.is_pending_verify() ? " | PENDING VERIFY" : "");
    if (const auto report = core_dump_.format_report(); !report.empty())
      fmt::print("\n=== previous reset ===\n{}\n", report);

    if (ota_.is_pending_verify() && cfg_.self_verify_after_s > 0)
      start_self_verify_timer();
    return true;
  }

  /// Ends a stalled USB OTA session (see OtaGuard); call from a periodic loop.
  void poll_ota() { ota_guard_.poll(ota_service_, true); }

  /// One telemetry sample, values in Config::channels order.
  void emit(std::span<const float> values) { telemetry_.emit(values); }

  /// Next queued console byte (from CDC or a console-module LINE frame), or -1.
  int getc() {
    std::lock_guard<std::mutex> lk(rx_mutex_);
    if (rx_.empty())
      return -1;
    const int c = static_cast<unsigned char>(rx_.front());
    rx_.pop_front();
    return c;
  }

  /// Queue a console line from another transport (the ethernet link) as if
  /// it had been typed on CDC: the app's console loop reads it with getc().
  void push_line(std::string_view line) { push_bytes(line); }
  /// Extra stdout sink (the ethernet link's LOG frames). Called from inside
  /// stdout writes on whatever task is printing: it must never block.
  void set_log_sink(std::function<void(std::span<const uint8_t>)> sink) {
    std::lock_guard<std::mutex> lk(sink_mutex_);
    log_sink_ = std::move(sink);
  }

  bool vendor_connected() const { return usb_.is_vendor_connected(); }
  /// The vendor-stream dispatcher, for application modules (register before or
  /// after start(); handlers run on the USB worker task).
  espp::DispatcherWorker &worker() { return link_; }
  /// Reply on the vendor stream (blocking, bounded): for request/reply modules.
  void reply(std::span<const uint8_t> frame) { usb_.write_vendor(frame); }
  espp::Ota &ota() { return ota_; }
  espp::CoreDump &core_dump() { return core_dump_; }
  espp::UsbDevice &usb() { return usb_; }

private:
  static espp::UsbDevice::Config make_usb_config(const Config &cfg) {
    espp::UsbDevice::Config u;
    u.pid = cfg.pid;
    u.manufacturer = "RAMMP / AT Dev";
    u.product = cfg.product;
    u.serial_number = cfg.serial;
    u.log_level = espp::Logger::Verbosity::WARN;
    espp::UsbDevice::VendorFunction vendor;
    vendor.interface_name = cfg.product + " (WebUSB)";
    vendor.webusb = true;
    vendor.landing_page_url = "esp-cpp.github.io/espp/apps/dispatcher_hub.html";
    u.vendor = vendor;
    espp::UsbDevice::CdcFunction cdc;
    cdc.interface_name = cfg.product + " console";
    cdc.route_console = false; // we own stdout (see route_stdout), so it reaches the vendor log too
    u.cdc = cdc;
    return u;
  }

  /// Telemetry and log frames are fire-and-forget. write_vendor() bounded-waits
  /// up to 250 ms for FIFO room, which with no host reading the vendor endpoint
  /// would turn every sample into a 250 ms stall of the producing loop (seen:
  /// the bench's 70 Hz poll fell to 4 Hz). So: room now, or drop silently.
  void send_best_effort(std::span<const uint8_t> f) {
    if (usb_.is_vendor_connected() && usb_.vendor_write_available() >= f.size())
      usb_.write_vendor(f);
  }

  // ---- console module -------------------------------------------------------
  void push_bytes(std::string_view s) {
    std::lock_guard<std::mutex> lk(rx_mutex_);
    for (char c : s) {
      if (rx_.size() >= kRxCap)
        rx_.pop_front();
      rx_.push_back(c);
    }
  }

  void handle_console(const espp::stream_frame::Frame &f) {
    if (f.is_reply() || f.type != kConsoleLine)
      return;
    std::string line(reinterpret_cast<const char *>(f.payload.data()), f.payload.size());
    line.push_back('\n');
    push_bytes(line);
    usb_.write_vendor(espp::stream_frame::build_frame(true, kConsoleModule, kConsoleAck));
  }

  // ---- system module --------------------------------------------------------
  void handle_system(const espp::stream_frame::Frame &f) {
    if (f.is_reply())
      return;
    if (f.type == kSystemReset) {
      const uint8_t which = kSystemReset;
      usb_.write_vendor(espp::stream_frame::build_frame(true, kSystemModule, kSystemOk,
                                                        std::span<const uint8_t>(&which, 1)));
      logger_.warn("reset requested over USB");
      lastline::note(selfrst::End::OPERATOR_USB); // PACE?restart: an operator's reset (D57)
      std::thread([] {
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        esp_restart();
      }).detach();
    } else if (f.type == kSystemInfo) {
      const auto app = ota_.running_app_description();
      const std::string json = fmt::format(
          "{{\"product\":\"{}\",\"project\":\"{}\",\"version\":\"{}\",\"built\":\"{} {}\","
          "\"partition\":\"{}\",\"pending_verify\":{},\"reset_reason\":\"{}\","
          "\"core_dump\":{},\"uptime_s\":{}}}",
          cfg_.product, app.project_name, app.version, app.date, app.time,
          ota_.running_partition_label(), ota_.is_pending_verify() ? "true" : "false",
          reset_reason_name(),
          core_dump_.has_core_dump() ? "true" : "false", esp_timer_get_time() / 1000000);
      usb_.write_vendor(espp::stream_frame::build_frame(
          true, kSystemModule, kSystemInfoReply,
          std::span<const uint8_t>(reinterpret_cast<const uint8_t *>(json.data()), json.size())));
    }
  }

  // ---- rollback -------------------------------------------------------------
  void start_self_verify_timer() {
    detach_named_thread("usb_verify", [this] {
      std::this_thread::sleep_for(std::chrono::seconds(cfg_.self_verify_after_s));
      if (!ota_.is_pending_verify())
        return; // a host already decided
      std::error_code ec;
      if (ota_.mark_app_valid(ec))
        logger_.info("image self-confirmed after {} s of healthy running", cfg_.self_verify_after_s);
      else
        logger_.error("self-confirm failed: {}", ec.message());
    });
  }

  // ---- stdout tee -----------------------------------------------------------
  static constexpr char kVfsPath[] = "/dev/democon";
  static constexpr size_t kRxCap = 2048;
  static inline DemoLink *s_instance{nullptr};
  static inline int s_uart_fd{-1};
  static inline std::atomic<bool> s_uart_wait{true};
  static inline std::atomic<uint32_t> s_uart_dropped{0};
  // stdout bytes on their way to the USB sinks. The USB writes run on a drain
  // task pinned to TinyUSB's own core, never on the printing task: a TinyUSB
  // write copies into its FIFO inside a spinlock critical section
  // (dcd_edpt_xfer_fifo), which on the printer's core masks interrupts up to
  // level 3 and spins against the TinyUSB task on the other core. When that
  // core also carries the PWM sampling ISR, a 3000-row capdump made 2.1 % of
  // samples late and froze the duties for up to 220 us (2026-10-23, PR #20).
  static constexpr size_t kTxBufBytes = 8192;
  static inline StreamBufferHandle_t s_tx{nullptr};
  static inline std::mutex s_tx_mutex; // a stream buffer takes one writer at a time
  static inline thread_local bool s_in_write{false};

  static int vfs_open(const char *, int, int) { return 0; }
  static int vfs_close(int) { return 0; }
  static int vfs_fstat(int, struct stat *st) {
    *st = {};
    st->st_mode = S_IFCHR;
    return 0;
  }
  static ssize_t vfs_write(int, const void *data, size_t size) {
    // A logging call made *by* the USB stack from inside a write would recurse
    // back into it; break the loop per task.
    bool &in_write = s_in_write;
    if (s_uart_fd >= 0) {
      if (s_uart_wait.load(std::memory_order_relaxed))
        ::write(s_uart_fd, data, size);
      else
        uart_write_what_fits(static_cast<const uint8_t *>(data), size);
    }
    if (in_write)
      return static_cast<ssize_t>(size);
    in_write = true;
    if (auto *self = s_instance) {
      const auto bytes = std::span<const uint8_t>(static_cast<const uint8_t *>(data), size);
      if (s_tx) {
        // Bounded wait for room, then drop: never block a printer for long.
        std::lock_guard<std::mutex> lk(s_tx_mutex);
        xStreamBufferSend(s_tx, data, size, pdMS_TO_TICKS(20));
      } else {
        self->usb_sinks(bytes); // no drain task: the old inline path
      }
      if (self->sink_mutex_.try_lock()) {
        if (self->log_sink_)
          self->log_sink_(bytes);
        self->sink_mutex_.unlock();
      }
    }
    in_write = false;
    return static_cast<ssize_t>(size);
  }

  /// The UART leg without the wait: as much as its transmit FIFO has room for
  /// right now, the rest counted and dropped. Straight to the FIFO, not through
  /// the UART VFS, whose write holds a lock for as long as the bytes take to
  /// leave. LF goes out as CR LF, as the VFS does. Two bytes stay free: a
  /// waiting writer on another task tests for two and then writes one. Two
  /// tasks here at once can still overfill it, and the UART then drops bytes
  /// of a log nobody is promised.
  static void uart_write_what_fits(const uint8_t *data, size_t size) {
#if defined(CONFIG_ESP_CONSOLE_UART_NUM) && CONFIG_ESP_CONSOLE_UART_NUM >= 0
    uart_dev_t *hw = UART_LL_GET_HW(CONFIG_ESP_CONSOLE_UART_NUM);
    const uint32_t room = uart_ll_get_txfifo_len(hw);
    size_t fits = room > 2 ? room - 2 : 0;
    size_t i = 0;
    for (; i < size; i++) {
      const size_t need = data[i] == '\n' ? 2 : 1;
      if (fits < need)
        break;
      if (data[i] == '\n') {
        const uint8_t cr = '\r';
        uart_ll_write_txfifo(hw, &cr, 1);
      }
      uart_ll_write_txfifo(hw, &data[i], 1);
      fits -= need;
    }
    if (i < size)
      s_uart_dropped.fetch_add((uint32_t)(size - i), std::memory_order_relaxed);
#else
    (void)data;
    (void)size;
#endif
  }

  void usb_sinks(std::span<const uint8_t> bytes) {
    if (usb_.is_cdc_connected() && usb_.cdc_write_available() >= bytes.size())
      usb_.write_cdc(bytes);
    // Only while a dashboard session is streaming telemetry (same reason as
    // stream_on_start = false). 13 = frame overhead (9-byte header + CRC-32).
    if (telemetry_.streaming() && usb_.is_vendor_connected() &&
        usb_.vendor_write_available() >= bytes.size() + 13)
      usb_.write_vendor(espp::stream_frame::build_frame(true, kConsoleModule, kConsoleLog, bytes));
  }

  // Drains s_tx into the USB sinks, on TinyUSB's core. Waits (bounded) for CDC
  // room instead of dropping: the printer is already decoupled.
  static void tx_task(void *) {
    s_in_write = true; // whatever the USB stack logs from here goes to the UART only
    static uint8_t chunk[512];
    for (;;) {
      const size_t n = xStreamBufferReceive(s_tx, chunk, sizeof(chunk), portMAX_DELAY);
      auto *self = s_instance;
      if (!self || n == 0)
        continue;
      // cppcheck-suppress shadowFunction ; the member, named as the accessor
      auto &usb = self->usb_;
      for (int i = 0; i < 50 && usb.is_cdc_connected() && usb.cdc_write_available() < n; i++)
        vTaskDelay(1);
      self->usb_sinks(std::span<const uint8_t>(chunk, n));
    }
  }

  void start_tx_task() {
    TaskHandle_t tusb = xTaskGetHandle("TinyUSB");
    const BaseType_t core = tusb ? xTaskGetCoreID(tusb) : tskNO_AFFINITY;
    s_tx = xStreamBufferCreate(kTxBufBytes, 1);
    if (!s_tx)
      return;
    // Below TinyUSB (5): it has to run to drain the FIFO this task fills.
    if (xTaskCreatePinnedToCore(tx_task, "con_tx", 4096, nullptr, 3, nullptr, core) != pdPASS) {
      vStreamBufferDelete(s_tx);
      s_tx = nullptr;
      return;
    }
    logger_.info("stdout -> USB drained on core {}", (int)core);
  }

  void route_stdout() {
    start_tx_task();
#if defined(CONFIG_ESP_CONSOLE_UART_NUM) && CONFIG_ESP_CONSOLE_UART_NUM >= 0
    char uart[16];
    std::snprintf(uart, sizeof(uart), "/dev/uart/%d", CONFIG_ESP_CONSOLE_UART_NUM);
    s_uart_fd = ::open(uart, O_WRONLY);
#endif
    esp_vfs_t vfs = {};
    vfs.flags = ESP_VFS_FLAG_DEFAULT;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    vfs.open = &vfs_open;
    vfs.write = &vfs_write;
    vfs.close = &vfs_close;
    vfs.fstat = &vfs_fstat;
#pragma GCC diagnostic pop
    if (esp_vfs_register(kVfsPath, &vfs, nullptr) != ESP_OK) {
      logger_.error("could not register the console VFS; stdout stays put");
      return;
    }
    fflush(stdout);
    if (freopen(kVfsPath, "w", stdout) == nullptr) {
      esp_vfs_unregister(kVfsPath);
      return;
    }
    // Line-buffered, into a buffer that is ours: a printf or ESP_LOGx line
    // then reaches vfs_write (the UART, the USB stream buffer, the ethernet
    // ring) as one write. Unbuffered, the C library wrote it one character at
    // a time, and each character took every sink's lock; on 2026-12-02 each
    // was also its own heap frame and TCP segment on the ethernet console
    // (wheel-coredumps.md, section 13). Nothing here prints a prompt or an
    // echo without a newline. A line longer than the buffer leaves in pieces.
    // If the library refuses, go back to unbuffered.
    static char s_stdout_buf[256];
    if (setvbuf(stdout, s_stdout_buf, _IOLBF, sizeof(s_stdout_buf)) != 0)
      setvbuf(stdout, nullptr, _IONBF, 0);
  }

  Config cfg_;
  espp::Logger logger_;
  espp::UsbDevice usb_;
  espp::Ota ota_;
  OtaGuard ota_guard_;
  espp::OtaService ota_service_;
  espp::CoreDump core_dump_;
  espp::CoreDumpService coredump_service_;
  espp::Telemetry telemetry_;
  espp::DispatcherWorker link_;

  std::mutex rx_mutex_;
  std::deque<char> rx_;
  std::mutex sink_mutex_;
  std::function<void(std::span<const uint8_t>)> log_sink_;
};

} // namespace demo
