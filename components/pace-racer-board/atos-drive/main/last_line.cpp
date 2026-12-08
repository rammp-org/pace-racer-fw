// The wheel's self-restart guards on the chip (D57). See last_line.hpp.

#include "last_line.hpp"

#include <atomic>

#include <esp_attr.h>
#include <esp_cpu_utils.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "hal/wdt_hal.h"
#include "soc/gpio_struct.h"
#include "soc/rtc.h"

#include "boot_record.hpp" // bootrec::reason_name

namespace {

// RTC slow memory: survives every reset but a power-on or a brownout.
RTC_NOINIT_ATTR selfrst::Note s_note;
RTC_NOINIT_ATTR selfrst::NetSnap s_snap;

// What begin() found. Written once, before any other task exists.
selfrst::End g_end = selfrst::End::NONE;
uint8_t g_reason = 0;
bool g_have_note = false, g_have_snap = false;
selfrst::Note g_note{};
selfrst::NetSnap g_snap{};

std::atomic<bool> g_rtc_armed{false}, g_boot_done{false}, g_netwd_on{false}, g_sup_watched{false};
std::atomic<uint32_t> g_boot_beat_ms{0}, g_netwd_beat_ms{0}, g_sup_beat_ms{0};
std::atomic<bool> g_ok{false};
std::atomic<uint32_t> g_ok_ms{0};
std::atomic<uint8_t> g_state{0xFF};
std::atomic<uint32_t> g_feeds{0}, g_withheld{0}, g_holds{0};
std::atomic<esp_task_wdt_user_handle_t> g_netwd_wdt{nullptr};
portMUX_TYPE g_rtc_mux = portMUX_INITIALIZER_UNLOCKED;

/// The DRV8353 ENABLE line (BSP MOTOR_ENABLE_PIN, spelled out as in
/// atos_drive.cpp's drv_reset_pulse). Low: gate drivers off, bridge Hi-Z.
constexpr uint32_t kMotorEnableGpio = 47;
static_assert(kMotorEnableGpio >= 32 && kMotorEnableGpio < 54, "out1 register bank");

/// The supervisor task runs this many ticks (10 ms) between two feeding decisions.
constexpr uint32_t kFeedEveryTicks = 25;
/// restart_ok() is stale (false) once the supervisor has not refreshed it for this long.
constexpr uint32_t kOkFreshMs = 1000;
/// A heartbeat this old at a task-watchdog timeout names its owner.
constexpr uint32_t kStaleAtTimeoutMs = 5000;

uint32_t now_ms() { return (uint32_t)(esp_timer_get_time() / 1000); }

void rtc_arm(uint32_t stage0_ms) {
  wdt_hal_context_t ctx = RWDT_HAL_CONTEXT_DEFAULT();
  const uint64_t hz = rtc_clk_slow_freq_get_hz();
  const uint32_t t0 = (uint32_t)((uint64_t)stage0_ms * hz / 1000);
  const uint32_t t1 = (uint32_t)(5000ULL * hz / 1000);
  portENTER_CRITICAL(&g_rtc_mux);
  wdt_hal_init(&ctx, WDT_RWDT, 0, false);
  wdt_hal_write_protect_disable(&ctx);
  // Stage 0 resets the digital system and keeps RTC memory (the note and the
  // flight recorder's mirror). Stage 1, if that did not take (a stalled CPU,
  // per IDF's esp_restart_noos), resets the RTC domain too.
  wdt_hal_config_stage(&ctx, WDT_STAGE0, t0, WDT_STAGE_ACTION_RESET_SYSTEM);
  wdt_hal_config_stage(&ctx, WDT_STAGE1, t1, WDT_STAGE_ACTION_RESET_RTC);
  wdt_hal_enable(&ctx);
  wdt_hal_write_protect_enable(&ctx);
  portEXIT_CRITICAL(&g_rtc_mux);
}

void rtc_feed() {
  wdt_hal_context_t ctx = RWDT_HAL_CONTEXT_DEFAULT();
  portENTER_CRITICAL(&g_rtc_mux);
  wdt_hal_write_protect_disable(&ctx);
  wdt_hal_feed(&ctx);
  wdt_hal_write_protect_enable(&ctx);
  portEXIT_CRITICAL(&g_rtc_mux);
}

void rtc_disarm() {
  wdt_hal_context_t ctx = RWDT_HAL_CONTEXT_DEFAULT();
  portENTER_CRITICAL(&g_rtc_mux);
  wdt_hal_write_protect_disable(&ctx);
  wdt_hal_disable(&ctx);
  wdt_hal_write_protect_enable(&ctx);
  portEXIT_CRITICAL(&g_rtc_mux);
}

void write_note(selfrst::End end, uint8_t who, uint32_t pc) {
  selfrst::Note n;
  n.end = (uint8_t)end;
  n.state = g_state.load(std::memory_order_relaxed);
  n.who = who;
  n.up_ms = now_ms();
  n.pc = pc;
  n.seal();
  s_note = n;
}

} // namespace

namespace lastline {

void begin() {
  const esp_reset_reason_t reason = esp_reset_reason();
  g_reason = (uint8_t)reason;
  const bool rtc_kept = reason != ESP_RST_POWERON && reason != ESP_RST_BROWNOUT;
  g_have_note = rtc_kept && s_note.valid() && s_note.end != 0;
  if (g_have_note)
    g_note = s_note;
  g_have_snap = rtc_kept && s_snap.valid();
  if (g_have_snap)
    g_snap = s_snap;
  g_end = selfrst::classify((uint8_t)reason, g_have_note ? &g_note : nullptr);
  // This boot's: an empty note, no snapshot until netwd writes one.
  s_note = {};
  s_note.seal();
  s_snap.magic = 0;
  g_boot_beat_ms.store(now_ms());
  rtc_arm(kRtcWdtMs);
  g_rtc_armed.store(true);
}

selfrst::End last_end() { return g_end; }

bool last_snap(selfrst::NetSnap &out) {
  if (g_have_snap)
    out = g_snap;
  return g_have_snap;
}

void fill(selfrst::Report &r) {
  r.end = (uint8_t)g_end;
  r.reason = bootrec::reason_name(g_reason);
  r.have_note = g_have_note;
  r.note = g_note;
  r.have_snap = g_have_snap;
  r.snap = g_snap;
  r.twdt_supervisor = g_sup_watched.load();
  r.twdt_netwd = g_netwd_wdt.load() != nullptr;
  r.rtc_armed = g_rtc_armed.load();
  r.restart_ok = restart_ok();
  r.rtc_feeds = g_feeds.load();
  r.rtc_withheld = g_withheld.load();
  r.netwd_holds = g_holds.load();
}

void boot_beat() {
  g_boot_beat_ms.store(now_ms());
  if (g_rtc_armed.load()) {
    rtc_feed();
    g_feeds.fetch_add(1, std::memory_order_relaxed);
  }
}

void boot_done() {
  boot_beat();
  g_boot_done.store(true);
}

void give_up() {
  g_rtc_armed.store(false);
  rtc_disarm();
}

// cppcheck-suppress funcArgNamesDifferent ; source as flashed
void supervisor_tick(uint8_t board_state, bool ok) {
  static uint32_t ticks = 0; // supervisor task only
  const uint32_t now = now_ms();
  g_sup_beat_ms.store(now, std::memory_order_relaxed);
  g_state.store(board_state, std::memory_order_relaxed);
  g_ok.store(ok, std::memory_order_relaxed);
  g_ok_ms.store(now, std::memory_order_relaxed);
  if (++ticks % kFeedEveryTicks != 0)
    return;
  // A stuck netwd must not restart a wheel that is being driven or holding:
  // while a restart is not allowed, its task-watchdog entry is fed from here.
  if (!ok)
    if (esp_task_wdt_user_handle_t h = g_netwd_wdt.load(); h != nullptr) {
      esp_task_wdt_reset_user(h);
      g_holds.fetch_add(1, std::memory_order_relaxed);
    }
  if (!g_rtc_armed.load())
    return;
  const selfrst::FeedInput in{
      .now_ms = now,
      .boot_done = g_boot_done.load(),
      .boot_beat_ms = g_boot_beat_ms.load(),
      .netwd_on = g_netwd_on.load(),
      .netwd_beat_ms = g_netwd_beat_ms.load(),
      .restart_ok = ok,
  };
  if (selfrst::should_feed(in)) {
    rtc_feed();
    g_feeds.fetch_add(1, std::memory_order_relaxed);
  } else {
    g_withheld.fetch_add(1, std::memory_order_relaxed);
  }
}

bool restart_ok() { return g_ok.load() && now_ms() - g_ok_ms.load() < kOkFreshMs; }

void set_supervisor_watched(bool on) { g_sup_watched.store(on); }

bool netwd_watch() {
  esp_task_wdt_user_handle_t h = nullptr;
  if (esp_task_wdt_add_user("netwd", &h) != ESP_OK)
    return false;
  g_netwd_beat_ms.store(now_ms());
  g_netwd_wdt.store(h);
  g_netwd_on.store(true);
  return true;
}

void netwd_tick() {
  g_netwd_beat_ms.store(now_ms(), std::memory_order_relaxed);
  if (esp_task_wdt_user_handle_t h = g_netwd_wdt.load(); h != nullptr)
    esp_task_wdt_reset_user(h);
}

void netwd_snapshot(const selfrst::NetSnap &snap) {
  selfrst::NetSnap s = snap;
  s.seal();
  s_snap = s;
}

void note(selfrst::End end) { write_note(end, 0, 0); }

} // namespace lastline

// ---- hooks into IDF -------------------------------------------------------------

// The task watchdog's timeout interrupt, before IDF's panic (task_wdt.c calls
// this weak symbol from task_wdt_isr). The ISR is not in IRAM, so neither is
// this; it only reads atomics and writes RTC memory.
extern "C" void esp_task_wdt_isr_user_handler(void) {
  const uint32_t now = now_ms();
  uint8_t who = 0;
  if (g_sup_watched.load() && now - g_sup_beat_ms.load() >= kStaleAtTimeoutMs)
    who |= selfrst::WHO_SUPERVISOR;
  if (g_netwd_on.load() && now - g_netwd_beat_ms.load() >= kStaleAtTimeoutMs)
    who |= selfrst::WHO_NETWD;
  const selfrst::End e = (who & selfrst::WHO_SUPERVISOR) ? selfrst::End::TWDT_SUPERVISOR
                         : (who & selfrst::WHO_NETWD)    ? selfrst::End::TWDT_NETWD
                                                         : selfrst::End::TWDT_OTHER;
  write_note(e, who, 0);
}

// -Wl,--wrap=esp_panic_handler (main/CMakeLists.txt), as IDF's own BT
// controller does. Runs with the other core stalled and possibly with the
// flash cache off: one register write, nothing else, then IDF's handler.
extern "C" void __real_esp_panic_handler(void *info);
extern "C" void IRAM_ATTR __wrap_esp_panic_handler(void *info) {
  GPIO.out1_w1tc.val = 1u << (kMotorEnableGpio - 32);
  __real_esp_panic_handler(info);
}

// -Wl,--wrap=esp_restart: every caller is named in the note. A caller that
// wrote its own note (netwd, the operator's RESET) keeps its End; any other
// is SW_OTHER. The return address goes in either way: decode it with
// addr2line against the ELF of the image that was running.
extern "C" void __real_esp_restart(void) __attribute__((noreturn));
extern "C" void __wrap_esp_restart(void) __attribute__((noreturn));
extern "C" void __wrap_esp_restart(void) {
  const uint32_t pc = esp_cpu_process_stack_pc((uint32_t)__builtin_return_address(0));
  selfrst::Note n = s_note;
  if (!n.valid() || n.end == 0) {
    write_note(selfrst::End::SW_OTHER, 0, pc);
  } else if (n.pc == 0) {
    n.pc = pc;
    n.seal();
    s_note = n;
  }
  __real_esp_restart();
}
