#pragma once

// The board's end of the ATOS wire: DHCP ethernet, one RTPS participant, one
// MotorCommand reader on this axis's command topic, one MotorTuning reader on
// its tuning topic, one MotorState writer on its state topic at Config::publish_hz
// (motor::kStateHz, 50 Hz).
//
// Lifecycle follows the IP address. The BSP's ethernet callbacks run on the
// event-loop task and must not block, so they only record the new address; the
// link task (publish rate, priority 5, unpinned, per the coexistence measurements)
// notices the change and starts or stops the participant itself. espp cannot
// auto-detect the interface on ESP targets, so the participant is created with
// the leased address and recreated on a new lease.
//
// The reader callback runs on the engine's receive thread. It hands the command
// to the supervisor and returns; every control decision is the supervisor's, on
// its own tick. The publish task uses the absolute-deadline pattern from the
// telemetry experiment so 50 Hz means 50 Hz, not 50 Hz minus publish time.
//
// Rebuild on silence (D47, link_watch.hpp): with a lease and the participant up
// but no MotorCommand for a few seconds, and the drive already stopped, the
// link task tears the participant down, keeps it down long enough for the
// MIB's lease on this board to run out, and brings it back on the current
// lease. That is the backstop for a MIB that rebooted with the same GUID while
// this board still held its old proxies (it then drops every new command).
//
// Network watchdog (D48, net_watch.hpp / net_monitor.hpp): a separate task
// watches below RTPS (traffic addressed to this board, lwIP's tcpip thread,
// this link task's tick) and restarts the ethernet driver, then the chip, when
// the board's own network has died; the chip only when restart_ok_fn says so.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <iterator>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "health.hpp"
#include "link_watch.hpp"
#include "logger.hpp"
#include "net_monitor.hpp"
#include "pace-racer-board.hpp"
#include "rtps/communication/EsppTransport.hpp" // the transport's default task configs
#include "rtps/entities/Domain.hpp" // sizeof(rtps::Domain): the participant's largest single allocation
#include "rtps/utils/Diagnostics.hpp"
#include "rtps_interface.hpp"
#include "rtps_participant.hpp"
#include "rtps_pubsub.hpp"
#include "task.hpp"

namespace atoslink {

using CommandFn = std::function<void(const rammp::MotorCommand &)>;
using TuningFn = std::function<void(const rammp::MotorTuning &)>;
using StateFn = std::function<rammp::MotorState()>;

/// What the rebuild backstop needs to know about the drive (linkwatch::drive_stopped).
struct Drive {
  rammp::BoardState state{rammp::BoardState::ARMED};
  bool console_drive{false}; ///< a console command is driving the bridge
};
using DriveFn = std::function<Drive()>;

struct Config {
  rammp::AxisId axis{rammp::AxisId::UNASSIGNED};
  CommandFn on_command;    ///< called on the RTPS receive thread; must be quick
  TuningFn on_tuning;      ///< same thread, same rule
  StateFn state_fn;        ///< sampled on the link task at publish time
  DriveFn drive_fn;        ///< sampled on the link task; unset = never rebuild on silence
  /// A chip restart may happen now (D57, linkwatch::restart_allowed as the
  /// supervisor task last decided it); unset = never. Read by netwd.
  std::function<bool()> restart_ok_fn;
  std::string hostname{"pace-racer"};
  uint32_t publish_hz{20};
};

struct Counters {
  std::atomic<uint32_t> rx{0};         ///< MotorCommands received
  std::atomic<uint32_t> rx_tune{0};    ///< MotorTunings received
  std::atomic<uint32_t> tx_ok{0};      ///< MotorStates published
  std::atomic<uint32_t> tx_fail{0};    ///< publish() returned false (no matched reader is one cause)
  std::atomic<uint32_t> overrun{0};    ///< publish deadline already passed
  std::atomic<uint32_t> restarts{0};   ///< participant (re)starts
  std::atomic<uint32_t> cmd_matched{0}; ///< remote writer found for our command reader
  std::atomic<uint32_t> state_matched{0}; ///< remote reader found for our state writer
  std::atomic<uint32_t> rebuilds{0};   ///< participant rebuilt because commands stopped (D47)
  std::atomic<uint32_t> ticks{0};      ///< link task ticks: the network watchdog's liveness signal
};

/// The RTPS reactor task's stack (D50; espp/rtps default 8192).
inline constexpr size_t kReactorStackBytes = 4096;

/// The tasks a participant runs, by the names espp/rtps gives them.
inline constexpr const char *kRtpsTasks[] = {"rtps_protocol", "rtps_reactor", "rtps_worker_0",
                                             "rtps_worker_1", "rtps_job_retry"};
inline constexpr size_t kRtpsTaskCount = sizeof(kRtpsTasks) / sizeof(kRtpsTasks[0]);

/// What the link task samples from the running participant every kSampleMs,
/// for the PACE?net and PACE?stacks replies (health.hpp). Only the link task
/// touches the participant: it alone starts and stops it. A value stays at its
/// last sample while the participant is down; -1 = never sampled.
struct Occupancy {
  std::atomic<int32_t> participants{-1};  ///< remote participants in the engine's table
  std::atomic<int32_t> cmd_writers{-1};   ///< remote writers matched to the command reader
  std::atomic<int32_t> tune_writers{-1};  ///< and to the tuning reader
  std::atomic<int32_t> state_readers{-1}; ///< remote readers matched to the state writer
  std::atomic<int32_t> stack_unused[kRtpsTaskCount] = {-1, -1, -1, -1, -1};
};

// espp::RtpsParticipant has no accessor for the engine's remote-participant
// table, the pool a full LAN exhausts first; the engine's own counter is
// public (rtps::Participant::getRemoteParticipantCount(), mutex-guarded). Same
// explicit-instantiation borrow as foc_sampler.hpp's BldcDriver ones
// ([temp.explicit]: access checks do not apply there). TODO: an upstream
// RtpsParticipant::stats() and delete this.
rtps::Participant *borrow_engine(const espp::RtpsParticipant &p);
template <auto Member> struct EngineBorrower {
  friend rtps::Participant *borrow_engine(const espp::RtpsParticipant &p) { return p.*Member; }
};
template struct EngineBorrower<&espp::RtpsParticipant::participant_>;

/// Heap floor for a rebuild on silence: below this much free internal heap
/// (with the participant up; the board idles near 34 KB, D46) something else is
/// eating the heap, or rebuilds are leaking, and the backstop waits.
inline constexpr size_t kRebuildMinFreeBytes = 16 * 1024;
/// Free internal heap a bring-up must leave over what the last participant
/// measured (R9). That measure is the difference in free heap across a
/// teardown, which undercounts what the bring-up peaks at (discovery arrives
/// while it allocates, and the receive path takes a 1472 B buffer per
/// datagram), and a failed `new` in there aborts: exceptions are off. 4 KB
/// was the margin when both chair wheels panicked on 2026-12-02. About 130 KB
/// is free with the participant down and it took about 80 KB, so 16 KB costs
/// nothing in normal use.
inline constexpr size_t kBringUpMarginBytes = 16 * 1024;
/// While the heap cannot take a participant, look again this often. The check
/// walks the heap for its largest block with interrupts masked on this core,
/// and the link task ticks at 50 Hz.
inline constexpr uint32_t kHeapRecheckMs = 1000;

class Link {
public:
  explicit Link(Config cfg)
      : cfg_(std::move(cfg)) {}

  /// Bring up ethernet (DHCP) and the link task. Returns false only if the
  /// W5500 could not be installed; a missing lease is not an error, the task
  /// waits for it.
  bool start(espp::PaceRacerBoard &bsp, espp::Logger &logger) {
    logger_ = &logger;
    if (cfg_.axis == rammp::AxisId::UNASSIGNED) {
      logger.warn("atos: axis unassigned; ethernet up, RTPS stays down ('axis <n>')");
    }
    espp::PaceRacerBoard::EthernetConfig ecfg;
    ecfg.hostname = cfg_.hostname;
    ecfg.use_dhcp = true;
    ecfg.on_got_ip = [this](const std::string &ip) {
      std::lock_guard<std::mutex> lk(ip_mutex_);
      ip_ = ip;
      ip_changed_.store(true, std::memory_order_release);
    };
    ecfg.on_ip_lost = [this]() {
      std::lock_guard<std::mutex> lk(ip_mutex_);
      ip_.clear();
      ip_changed_.store(true, std::memory_order_release);
    };
    std::error_code ec;
    if (!bsp.init_ethernet(ecfg, ec)) {
      logger.error("atos: ethernet init failed: {}", ec.message());
      return false;
    }
    task_ = espp::Task::make_unique(espp::Task::Config{
        .callback = [this](std::mutex &m, std::condition_variable &cv) { return tick(m, cv); },
        .task_config = {.name = "AtosLink", .stack_size_bytes = 8 * 1024, .priority = 5, .core_id = -1},
        .log_level = espp::Logger::Verbosity::WARN,
    });
    task_->start();
    start_monitor(bsp);
    return true;
  }

  /// The network watchdog, or nullptr if it could not start.
  const netmon::Monitor *monitor() const { return monitor_.get(); }

  void stop() {
    if (task_) {
      task_->stop();
      task_.reset();
    }
    tear_down();
  }

  bool up() const { return participant_ != nullptr; }
  /// The participant is running (any thread: the atomic PACE?net reads).
  bool rtps_up() const { return up_.load(std::memory_order_relaxed); }

  /// Take the participant down until resume(), freeing its heap (the Domain and
  /// the engine's tasks; ~65 KB on espp/rtps 1.4.3) for an OTA. The link task
  /// does the teardown, so nothing else touches the participant; this waits
  /// (up to 3 s) until it has. Commands stop, so the supervisor's command
  /// watchdog takes over, as on a lost lease.
  void suspend() {
    torn_down_.store(false);
    suspended_.store(true);
    ip_changed_.store(true, std::memory_order_release);
    for (int i = 0; i < 300 && !torn_down_.load(); i++)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  /// Undo suspend(): the link task brings the participant back on the
  /// current lease, the same path as a new lease.
  void resume() {
    suspended_.store(false);
    ip_changed_.store(true, std::memory_order_release);
  }
  std::string ip() const {
    std::lock_guard<std::mutex> lk(ip_mutex_);
    return ip_;
  }
  const Counters &counters() const { return counters_; }
  const Occupancy &occupancy() const { return occupancy_; }

  /// The RTPS part of the PACE?net reply (any thread: atomics only).
  void fill(health::Net &n) const {
    n.rtps_up = up_.load(std::memory_order_relaxed);
    n.restarts = counters_.restarts.load(std::memory_order_relaxed);
    n.rebuilds = counters_.rebuilds.load(std::memory_order_relaxed);
    n.rx_cmd = counters_.rx.load(std::memory_order_relaxed);
    n.rx_tune = counters_.rx_tune.load(std::memory_order_relaxed);
    n.tx_ok = counters_.tx_ok.load(std::memory_order_relaxed);
    n.tx_fail = counters_.tx_fail.load(std::memory_order_relaxed);
    n.overrun = counters_.overrun.load(std::memory_order_relaxed);
    n.cmd_matched = counters_.cmd_matched.load(std::memory_order_relaxed);
    n.state_matched = counters_.state_matched.load(std::memory_order_relaxed);
    n.participants = occupancy_.participants.load(std::memory_order_relaxed);
    n.participants_max = rtps::Config::SPDP_MAX_NUMBER_FOUND_PARTICIPANTS;
    n.cmd_writers = occupancy_.cmd_writers.load(std::memory_order_relaxed);
    n.tune_writers = occupancy_.tune_writers.load(std::memory_order_relaxed);
    n.state_readers = occupancy_.state_readers.load(std::memory_order_relaxed);
    n.proxies_max = rtps::Config::NUM_WRITER_PROXIES_PER_READER;
    n.unexpected_sn = rtps::Diagnostics::StatefulReader::sfr_unexpected_sn.load();
    n.history_drops = rtps::Diagnostics::Writer::history_overwrite_drops.load();
  }

private:
  static constexpr uint32_t kSampleMs = 5000;

  bool tick(std::mutex &m, std::condition_variable &cv) {
    static auto next = std::chrono::steady_clock::now();
    counters_.ticks.fetch_add(1, std::memory_order_relaxed);
    const auto now_ms = [] {
      return (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(
                 std::chrono::steady_clock::now().time_since_epoch())
          .count();
    };

    if (ip_changed_.exchange(false, std::memory_order_acq_rel)) {
      tear_down();
      want_up_ = true;
      torn_down_.store(suspended_.load() && !participant_);
      next = std::chrono::steady_clock::now();
    }
    // Bring the participant up on the current lease, unless a rebuild's hold
    // is still running or the heap could not take it (a failed new aborts).
    if (retry_pending_ && now_ms() - retry_from_ms_ >= 5000)
      retry_pending_ = false;
    if (want_up_ && !watch_.holding_down(now_ms()) && !retry_pending_) {
      // cppcheck-suppress shadowFunction ; this->ip() named on purpose
      const std::string ip = this->ip();
      if (suspended_.load() || ip.empty() || cfg_.axis == rammp::AxisId::UNASSIGNED) {
        want_up_ = false;
        retry_pending_ = false;
      } else if (heap_wait_logged_ && now_ms() - heap_checked_ms_ < kHeapRecheckMs) {
        // Checked less than a second ago and it did not fit: not yet.
      } else if (heap_fits_participant()) {
        want_up_ = false;
        heap_wait_logged_ = false;
        if (!bring_up(ip)) {
          // Try again in a while: after a rebuild there is no old participant
          // to fall back on.
          want_up_ = true;
          retry_pending_ = true;
          retry_from_ms_ = now_ms();
        }
        next = std::chrono::steady_clock::now();
      } else {
        heap_checked_ms_ = now_ms();
        if (!heap_wait_logged_) {
          heap_wait_logged_ = true;
          logger_->warn("atos: RTPS stays down until the heap can hold it (free {} largest {}; "
                        "needs free {} + {} and a {} B block)",
                        heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                        heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL), participant_bytes_,
                        kBringUpMarginBytes, sizeof(rtps::Domain) + 256);
        }
      }
    }
    watch_silence(now_ms());
    if (participant_ && now_ms() - sampled_ms_ >= kSampleMs)
      sample_participant(now_ms());

    if (publisher_ && cfg_.state_fn) {
      // With the cable out the address stays for up to 120 s
      // (CONFIG_ESP_NETIF_LOST_IP_TIMER) and so does the participant, and
      // every send lwIP refuses costs an error line and a heap string inside
      // espp's socket, under the facade's, the writer's and the transport's
      // mutexes (espp audit E8). Nothing can leave anyway: skip the publish.
      if (!espp::PaceRacerBoard::get().ethernet_link_up()) {
        counters_.tx_fail.fetch_add(1, std::memory_order_relaxed);
      } else if (publisher_->publish(cfg_.state_fn())) {
        counters_.tx_ok.fetch_add(1, std::memory_order_relaxed);
      } else {
        counters_.tx_fail.fetch_add(1, std::memory_order_relaxed);
      }
    }

    const auto period = std::chrono::microseconds(1000000 / (cfg_.publish_hz ? cfg_.publish_hz : 20));
    next += period;
    const auto now = std::chrono::steady_clock::now();
    if (next <= now) {
      counters_.overrun.fetch_add(1, std::memory_order_relaxed);
      next = now; // resync rather than burst
      return false;
    }
    std::unique_lock<std::mutex> lk(m);
    cv.wait_until(lk, next);
    return false;
  }

  void start_monitor(espp::PaceRacerBoard &bsp) {
    auto *eth = bsp.ethernet();
    monitor_ = std::make_unique<netmon::Monitor>(netmon::Monitor::Config{
        .eth = bsp.eth_handle(),
        .netif = eth ? eth->netif() : nullptr,
        .link_up = [&bsp]() { return bsp.ethernet_link_up(); },
        .has_ip = [this]() { return !ip().empty(); },
        .drive_stopped =
            [this]() {
              const Drive d = cfg_.drive_fn ? cfg_.drive_fn() : Drive{};
              return linkwatch::drive_stopped(d.state, d.console_drive);
            },
        .restart_ok = cfg_.restart_ok_fn,
        .cmd_rx = [this]() { return counters_.rx.load(std::memory_order_relaxed); },
        .link_ticks = [this]() { return counters_.ticks.load(std::memory_order_relaxed); },
        .rtps_restarts = [this]() { return counters_.restarts.load(std::memory_order_relaxed); },
        .rtps_rebuilds = [this]() { return counters_.rebuilds.load(std::memory_order_relaxed); },
        .logger = logger_,
    });
    if (!monitor_->start()) {
      logger_->error("atos: network watchdog failed to start");
      monitor_.reset();
    }
  }

  /// The rebuild backstop (D47): one step per tick; on REBUILD, tear down and
  /// let the bring-up above wait out the hold.
  void watch_silence(uint32_t now) {
    const Drive drive = cfg_.drive_fn ? cfg_.drive_fn() : Drive{};
    const uint32_t silent = watch_.silence_ms(now);
    const auto d = watch_.step(linkwatch::Input{
        .now_ms = now,
        .rx = counters_.rx.load(std::memory_order_relaxed),
        .up = participant_ != nullptr,
        .state = drive.state,
        .console_drive = drive.console_drive,
        .heap_ok = heap_caps_get_free_size(MALLOC_CAP_INTERNAL) >= kRebuildMinFreeBytes,
    });
    if (d != last_decision_) {
      if (d == linkwatch::Decision::HELD_DRIVE)
        logger_->warn("atos: no MotorCommand for {:.1f} s; rebuild waits, the drive is not "
                      "stopped (state {}, console {})",
                      silent / 1000.0f, (int)drive.state, drive.console_drive);
      else if (d == linkwatch::Decision::HELD_HEAP)
        logger_->warn("atos: no MotorCommand for {:.1f} s; rebuild waits for heap (free {} < {})",
                      silent / 1000.0f, heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                      kRebuildMinFreeBytes);
      last_decision_ = d;
    }
    if (d != linkwatch::Decision::REBUILD)
      return;
    const size_t before = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    tear_down();
    const size_t after = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    // Task stacks freed by the idle task later are not in this yet: an
    // undercount, so the bring-up check below can only be too lenient.
    if (after > before)
      participant_bytes_ = after - before;
    want_up_ = true;
    counters_.rebuilds.fetch_add(1, std::memory_order_relaxed);
    logger_->warn("atos: no MotorCommand for {:.1f} s (state {}); RTPS rebuild #{}, down {} s | "
                  "freed {} B, heap free {} largest {}",
                  silent / 1000.0f, (int)drive.state, watch_.rebuilds(),
                  watch_.policy().down_ms / 1000, (long)after - (long)before, after,
                  heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
  }

  /// The participant's biggest single allocation is the Domain (28,752 B on
  /// this build, D46); the whole participant took participant_bytes_ the last
  /// time it was torn down (0 = not measured yet, only the Domain is checked).
  bool heap_fits_participant() const {
    return heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) >= sizeof(rtps::Domain) + 256 &&
           heap_caps_get_free_size(MALLOC_CAP_INTERNAL) >= participant_bytes_ + kBringUpMarginBytes;
  }

  bool bring_up(const std::string &ip) {
    espp::RtpsParticipant::Config pcfg;
    pcfg.interface_address = ip;
    pcfg.on_publisher_matched = [this]() {
      counters_.state_matched.fetch_add(1, std::memory_order_relaxed);
    };
    pcfg.on_subscriber_matched = [this]() {
      counters_.cmd_matched.fetch_add(1, std::memory_order_relaxed);
    };
    pcfg.log_level = espp::Logger::Verbosity::WARN;
    // The reactor loop only select()s and hands readable sockets to the
    // workers; it runs no reader callback. espp/rtps gives it the workers'
    // 8 KB stack (THREAD_POOL_READER_STACKSIZE covers both); espp's own
    // SocketReactor default for the same loop is 4 KB. 4 KB back to the heap
    // per participant (D50); 'atos' prints what it leaves unused.
    pcfg.tasks.reactor = rtps::EsppTransport::TaskConfig{}.reactor_task;
    pcfg.tasks.reactor->stack_size_bytes = kReactorStackBytes;
    participant_ = std::make_unique<espp::RtpsParticipant>(pcfg);
    if (!participant_->start()) {
      logger_->error("atos: participant start failed on {}", ip);
      participant_.reset();
      return false;
    }
    const auto &axis = rammp::axis(cfg_.axis);
    publisher_ = std::make_unique<espp::Publisher<rammp::MotorState>>(
        *participant_,
        espp::Publisher<rammp::MotorState>::Config{.topic = axis.state.name,
                                                   .type_name = axis.state.type});
    subscriber_ = std::make_unique<espp::Subscriber<rammp::MotorCommand>>(
        *participant_,
        espp::Subscriber<rammp::MotorCommand>::Config{
            .topic = axis.command.name,
            .type_name = axis.command.type,
            .on_message =
                [this](const rammp::MotorCommand &c) {
                  counters_.rx.fetch_add(1, std::memory_order_relaxed);
                  if (cfg_.on_command)
                    cfg_.on_command(c);
                },
        });
    tuning_sub_ = std::make_unique<espp::Subscriber<rammp::MotorTuning>>(
        *participant_,
        espp::Subscriber<rammp::MotorTuning>::Config{
            .topic = axis.tuning.name,
            .type_name = axis.tuning.type,
            .on_message =
                [this](const rammp::MotorTuning &t) {
                  counters_.rx_tune.fetch_add(1, std::memory_order_relaxed);
                  if (cfg_.on_tuning)
                    cfg_.on_tuning(t);
                },
        });
    if (!publisher_->is_valid() || !subscriber_->is_valid() || !tuning_sub_->is_valid()) {
      logger_->error("atos: endpoint registration failed");
      tear_down();
      return false;
    }
    counters_.restarts.fetch_add(1, std::memory_order_relaxed);
    logger_->info("atos: up on {} as {} (cmd '{}', state '{}', tuning '{}')", ip, axis.segment,
                  axis.command.name, axis.state.name, axis.tuning.name);
    tasks_lookups_ = 2; // at the next two samples, so a task created late is found
    sampled_ms_ = (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count();
    up_.store(true, std::memory_order_relaxed);
    return true;
  }

  /// The participant's task handles, by name. A name lookup holds the kernel
  /// lock with interrupts masked, so it runs twice after a participant comes
  /// up, only with the drive stopped, and never from a poll: the handles are
  /// then good until this task tears the participant down.
  void find_rtps_tasks() {
    for (size_t i = 0; i < kRtpsTaskCount; i++)
      if (!rtps_tasks_[i])
        rtps_tasks_[i] = xTaskGetHandle(kRtpsTasks[i]);
  }

  /// Table occupancy and stack marks of the running participant (link task).
  void sample_participant(uint32_t now) {
    sampled_ms_ = now;
    if (!participant_)
      return;
    if (tasks_lookups_ > 0) {
      const Drive d = cfg_.drive_fn ? cfg_.drive_fn() : Drive{};
      if (linkwatch::drive_stopped(d.state, d.console_drive)) {
        tasks_lookups_--;
        find_rtps_tasks();
      }
    }
    const auto &axis = rammp::axis(cfg_.axis);
    if (rtps::Participant *engine = borrow_engine(*participant_))
      occupancy_.participants.store((int32_t)engine->getRemoteParticipantCount(),
                                    std::memory_order_relaxed);
    occupancy_.cmd_writers.store((int32_t)participant_->matched_writers(axis.command.name),
                                 std::memory_order_relaxed);
    occupancy_.tune_writers.store((int32_t)participant_->matched_writers(axis.tuning.name),
                                  std::memory_order_relaxed);
    occupancy_.state_readers.store((int32_t)participant_->matched_readers(axis.state.name),
                                   std::memory_order_relaxed);
    for (size_t i = 0; i < kRtpsTaskCount; i++)
      if (rtps_tasks_[i])
        occupancy_.stack_unused[i].store((int32_t)uxTaskGetStackHighWaterMark(rtps_tasks_[i]),
                                         std::memory_order_relaxed);
  }

  void tear_down() {
    if (participant_) {
      // The last word on this participant's stacks and tables, then forget
      // its task handles: they die with it.
      sample_participant(sampled_ms_);
      std::fill(std::begin(rtps_tasks_), std::end(rtps_tasks_), nullptr);
      up_.store(false, std::memory_order_relaxed);
      // Stop first: reader callbacks live on the participant until it stops.
      participant_->stop();
    }
    tuning_sub_.reset();
    subscriber_.reset();
    publisher_.reset();
    participant_.reset();
  }

  Config cfg_;
  espp::Logger *logger_{nullptr};
  mutable std::mutex ip_mutex_;
  std::string ip_;
  std::atomic<bool> ip_changed_{false};
  std::atomic<bool> suspended_{false};  ///< suspend() until resume(): no participant
  std::atomic<bool> torn_down_{false};  ///< the link task has acted on suspend()
  // Link task only.
  bool want_up_{false};                 ///< bring the participant up when the hold and the heap allow
  bool heap_wait_logged_{false};
  size_t participant_bytes_{0};         ///< heap the last teardown freed
  uint32_t heap_checked_ms_{0};         ///< when the heap last failed the bring-up check
  bool retry_pending_{false};           ///< a bring-up failed: wait 5 s before the next
  uint32_t retry_from_ms_{0};
  linkwatch::Watch watch_;
  linkwatch::Decision last_decision_{linkwatch::Decision::WAIT};
  std::unique_ptr<espp::RtpsParticipant> participant_;
  std::unique_ptr<espp::Publisher<rammp::MotorState>> publisher_;
  std::unique_ptr<espp::Subscriber<rammp::MotorCommand>> subscriber_;
  std::unique_ptr<espp::Subscriber<rammp::MotorTuning>> tuning_sub_;
  std::unique_ptr<espp::Task> task_;
  std::unique_ptr<netmon::Monitor> monitor_;
  Counters counters_;
  Occupancy occupancy_;
  std::atomic<bool> up_{false}; ///< participant_ != nullptr, for other threads
  // Link task only.
  TaskHandle_t rtps_tasks_[kRtpsTaskCount] = {};
  uint8_t tasks_lookups_{0};
  uint32_t sampled_ms_{0};
};

} // namespace atoslink
