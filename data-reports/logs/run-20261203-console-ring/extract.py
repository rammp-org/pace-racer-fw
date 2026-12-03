#!/usr/bin/env python3
"""Cut the soak logger's files into the CSVs of this directory.

    extract.py <soak dir> <health_poll.jsonl> [out dir]

<soak dir> holds the logger's pace.csv (PACE? on udp :5556 every 10 s),
atos.csv (one `atos` console session on tcp :5555 per wheel every 120 s) and
ping.csv (1 Hz). <health_poll.jsonl> is the 15 s PACE?health / PACE?net poll of
drive_left that ran from 02:14 to 02:53 on 2026-12-03.

Times are the chair Jetson's clock, EST. A test's window is [t0, t0 + length],
t0 from the stress runner's own record of that test.
"""
import csv
import json
import os
import sys
import time

# (test, run, console sampler, t0 epoch, length s). t0 from the runner's records:
# stress-run-before.json, console-confound/phase-{B,C}.json, the after-run's
# stress-run-after-mib.json.
TESTS = [
    ("T5", "before-run", "on", 1796272384.63, 300),
    ("T5", "phase B", "off", 1796275602.83, 300),
    ("T5", "phase C", "on", 1796276624.22, 300),
    ("T5", "after-run", "on", 1796282613.27, 300),
    ("T1b", "before-run", "on", 1796273061.26, 600),
    ("T1b", "phase B", "off", 1796275903.63, 600),
    ("T1b", "phase C", "on", 1796276931.72, 600),
    ("T1b", "after-run", "on", 1796283751.78, 600),
]
WHEELS = ("drive_left", "drive_right")
FW = {"v0.1.0-44-g462b152": "0.4.15", "v0.1.0-64-gee1963e": "0.4.19"}


def iso(ep):
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(ep)) + ("%.1f" % (ep % 1))[1:]


def rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def main():
    soak, poll = sys.argv[1], sys.argv[2]
    out = sys.argv[3] if len(sys.argv) > 3 else os.path.dirname(os.path.abspath(__file__))
    os.environ["TZ"] = "America/New_York"
    time.tzset()

    pace = [r for r in rows(os.path.join(soak, "pace.csv")) if r["label"] in WHEELS]
    atos = [r for r in rows(os.path.join(soak, "atos.csv")) if r["label"] in WHEELS]
    ping = [r for r in rows(os.path.join(soak, "ping.csv")) if r["label"] in WHEELS]
    last_log = max(float(r["epoch"]) for r in pace)

    # Resets: PACE? uptime going backwards. The boot is at (row time - uptime),
    # known to 1 s because uptime is whole seconds.
    resets = []
    prev = {}
    for r in pace:
        if r["ok"] != "1":
            continue
        w, ep, up = r["label"], float(r["epoch"]), int(r["uptime_s"])
        if w in prev and up < prev[w][1]:
            resets.append({"wheel": w, "boot": ep - up, "reason": r["reset_reason"], "version": r["version"],
                           "uptime_before_s": prev[w][1], "seen": ep})
        prev[w] = (ep, up)

    # Console sessions. A row with a reply is stamped as the session closes. A
    # row without one is stamped when the 2 s read gives up, so it opened 2 s
    # earlier. A refused or timed-out connect is not a session; nor is a skip.
    sessions = []
    for r in atos:
        ep, note = float(r["epoch"]), r["note"]
        if r["ok"] == "1":
            kind, opened = "replied", ep
        elif note.startswith("no #atos"):
            kind, opened = "no reply", ep - 2.0
        else:
            continue
        sessions.append({"wheel": r["label"], "opened": opened, "row": ep, "result": kind, "note": note,
                         "heap_free": r["heap_free"], "heap_min": r["heap_min"], "heap_largest": r["heap_largest"]})

    def version_at(w, ep):
        v = ""
        for r in pace:
            if r["label"] == w and r["ok"] == "1" and float(r["epoch"]) <= ep:
                v = r["version"]
        return v

    ev, summ = [], []
    for test, run, sampler, t0, length in TESTS:
        t1 = t0 + length
        covered = min(last_log, t1) - t0
        for w in WHEELS:
            fw = FW.get(version_at(w, t0), "?")
            rs = [x for x in resets if x["wheel"] == w and t0 <= x["boot"] <= t1]
            ss = [x for x in sessions if x["wheel"] == w and t0 <= x["opened"] <= t1]
            # A session "ended in a reset" when the wheel booted within 6 s of its opening.
            hit = [s for s in ss if any(-1.0 <= x["boot"] - s["opened"] <= 6.0 for x in rs)]
            pg = [x for x in ping if x["label"] == w and t0 <= float(x["epoch"]) <= t1]
            mins = [int(s["heap_min"]) for s in ss if s["heap_min"]]
            frees = [int(s["heap_free"]) for s in ss if s["heap_free"]]
            summ.append({
                "test": test, "run": run, "t0_est": iso(t0), "length_s": length, "log_covers_s": round(covered),
                "console_sampler": sampler, "wheel": w, "fw": fw,
                "resets": len(rs), "reset_reasons": " ".join(x["reason"] for x in rs),
                "console_sessions": len(ss), "sessions_with_reply": sum(s["result"] == "replied" for s in ss),
                "sessions_ended_in_reset": len(hit),
                "heap_free_in_sessions_min_B": min(frees) if frees else "",
                "heap_free_in_sessions_max_B": max(frees) if frees else "",
                "heap_min_since_boot_first_B": mins[0] if mins else "",
                "heap_min_since_boot_last_B": mins[-1] if mins else "",
                "ping_lost": sum(x["ok"] != "1" for x in pg), "ping_sent": len(pg),
            })
            for s in ss:
                ev.append({"test": test, "run": run, "console_sampler": sampler, "wheel": w, "fw": fw,
                           "event": "console session", "t_s": round(s["opened"] - t0, 1), "est": iso(s["opened"]),
                           "detail": s["result"], "heap_free_B": s["heap_free"], "heap_min_B": s["heap_min"]})
            for x in rs:
                ev.append({"test": test, "run": run, "console_sampler": sampler, "wheel": w, "fw": fw,
                           "event": "reset", "t_s": round(x["boot"] - t0, 1), "est": iso(x["boot"]),
                           "detail": x["reason"], "heap_free_B": "", "heap_min_B": ""})

    def write(name, data):
        with open(os.path.join(out, name), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(data[0].keys()))
            w.writeheader()
            w.writerows(data)

    write("test_events.csv", sorted(ev, key=lambda e: (e["test"], e["est"])))
    write("test_summary.csv", summ)

    # Every reset of either wheel in the logger's run, for the flood rows.
    resets.sort(key=lambda x: x["boot"])
    write("wheel_resets.csv", [{"est": iso(x["boot"]), "wheel": x["wheel"], "fw_booted": FW.get(x["version"], "?"),
                                "reset_reason": x["reason"], "uptime_before_s": x["uptime_before_s"]} for x in resets])

    # drive_left on fw 0.4.19: PACE?health every 15 s.
    hp = []
    with open(poll) as f:
        for line in f:
            d = json.loads(line)
            h = d.get("left_health")
            if not isinstance(h, dict) or h.get("reply") != "health":
                continue
            hp.append({
                "est": d["iso"], "uptime_s": h["uptime_s"],
                "heap_free_B": h["heap"]["free"], "heap_min_B": h["heap"]["min"], "heap_largest_B": h["heap"]["largest"],
                "boot_reason": h["boot"]["reason"], "boots": h["boot"]["boots"], "boots_wdt": h["boot"]["wdt"],
                "boots_panic": h["boot"]["panic"], "drive_state": h["drive"]["state"], "drive_fault": h["drive"]["fault"],
                "tick_gap_max_ms": h["drive"]["tick_gap_max_ms"], "cmd_gap_max_ms": h["cmd"]["gap_max_ms"],
                "cmd_gaps_half_wd": h["cmd"]["gaps_half"], "cmd_gaps_wd": h["cmd"]["gaps_wd"],
                "cmd_seq_lost": h["cmd"]["seq_lost"], "cmd_wd_trips": h["cmd"]["wd_trips"],
                "sampler_n": h["sampler"]["n"], "sampler_late": h["sampler"]["late"],
                "sampler_isr_max_us": h["sampler"]["isr_max_us"],
                "console_log_dropped": h["console"]["log_dropped"], "console_log_peak_B": h["console"]["log_peak"],
                "console_uart_dropped": h["console"]["uart_dropped"],
            })
    write("drive_left_health.csv", hp)
    print("ok: %d events, %d summary rows, %d resets, %d health rows; logs end %s"
          % (len(ev), len(summ), len(resets), len(hp), iso(last_log)))


if __name__ == "__main__":
    main()
