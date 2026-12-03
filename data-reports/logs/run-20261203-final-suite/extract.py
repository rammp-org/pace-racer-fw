#!/usr/bin/env python3
"""Cut the stress runner's records of the final run into the CSVs of this directory.

    extract.py <stress-run-final.json> <stress-run-after-mib.json> <wheel_poll_hn.jsonl> [out dir]

<stress-run-final.json> is the record of the run of 2026-12-03, 08:10 to 09:12
EST, with both wheels on fw 0.4.20. <stress-run-after-mib.json> holds, under
comparison[].before, the same per-test figures for the first run of 12-02 with
both wheels on fw 0.4.15. <wheel_poll_hn.jsonl> is the final run's 10 s poll of
PACE?, PACE?health and PACE?net on both wheels. None of the three is in the repo.
"""
import csv
import json
import os
import sys

WHEELS = (("drive_left", "left"), ("drive_right", "right"))


def g(o, *path):
    for k in path:
        if not isinstance(o, dict) or k not in o:
            return ""
        o = o[k]
    return "" if o is None else o


def write(out, name, data):
    with open(os.path.join(out, name), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(data[0].keys()))
        w.writeheader()
        w.writerows(data)


def main():
    final = json.load(open(sys.argv[1]))
    before = {}
    for c in json.load(open(sys.argv[2]))["comparison"]:
        before.setdefault(c["before"]["test"], c["before"])  # the first run of each test
    out = sys.argv[4] if len(sys.argv) > 4 else os.path.dirname(os.path.abspath(__file__))

    suite, cmp_rows = [], []
    for r in final["records"]:
        m = r["final_metrics"]
        b = before.get(r["test"], {})
        for w, _ in WHEELS:
            h, p, s, ba = m["wheel_health"][w], m["ping"][w], m["spdp"][w], m["wheel_rtps_before_after"][w]
            resets = m["wheels_soak"][w]["resets"]
            suite.append({
                "test": r["test"], "start_est": r["t0_iso"], "window_s": m["window_s"], "runner_rc": r["rc"],
                "pace_stacks_polled": int(bool(m["pace_stacks_polled_in_window"])), "wheel": w, "fw": "0.4.20",
                "resets": len(resets), "reset_reasons": " ".join(x["reset_reason"] for x in resets),
                "reset_boot_est": " ".join(x["boot_iso"] for x in resets),
                "ping_sent": p["n"], "ping_lost": p["lost"], "ping_rtt_max_ms": p["rtt_max_ms"],
                "pace_polls": h["polls"], "pace_unanswered": h["pace_unanswered"], "health_unanswered": h["health_unanswered"],
                "announce_gaps_over_3s": g(s, "gt_3p0_s"), "announce_interval_max_s": s["max_interval_s"],
                "heap_free_low_B": g(h, "heap_free_low"), "heap_min_lowest_B": g(h, "heap_min_lowest"),
                "rx_shed_delta": g(h, "net", "rx_shed_delta"),
                "console_log_dropped_delta_B": g(h, "console", "log_dropped_delta"), "console_log_peak_B": g(h, "console", "log_peak_max"),
                "sampler_late_pct": g(h, "sampler", "late_pct"), "sampler_isr_max_us": g(h, "sampler", "isr_max_us"),
                "cmd_gap_recent_max_ms": g(h, "cmd", "gap_recent_ms_max"), "cmd_gaps_wd_delta": g(h, "cmd", "gaps_wd_delta"),
                "cmd_wd_trips_delta": g(h, "cmd", "wd_trips_delta"),
                "rtps_restarts_before": g(ba, "before", "restarts"), "rtps_rebuilds_before": g(ba, "before", "rebuilds"),
                "rtps_restarts_after": g(ba, "after", "restarts"), "rtps_rebuilds_after": g(ba, "after", "rebuilds"),
            })
            br = g(b, "wheels", w, "resets") or []
            cmp_rows.append({
                "test": r["test"], "wheel": w,
                "before_fw": "0.4.15", "before_start_est": g(b, "t0_iso"), "before_window_s": g(b, "window_s"),
                "before_resets": len(br), "before_reset_reasons": " ".join(x["reset_reason"] for x in br),
                "before_ping_lost": g(b, "ping", w, "lost"), "before_ping_sent": g(b, "ping", w, "n"),
                "final_fw": "0.4.20", "final_start_est": r["t0_iso"], "final_window_s": m["window_s"],
                "final_resets": len(resets), "final_reset_reasons": " ".join(x["reset_reason"] for x in resets),
                "final_ping_lost": p["lost"], "final_ping_sent": p["n"],
            })
    write(out, "suite_wheels.csv", suite)
    write(out, "resets_before_final.csv", cmp_rows)

    # Part B: everything at once for 15 minutes.
    pb = final["part_b"]
    win, pre = pb["window"], pb["snapshots"]["partB-pre"]
    rows = []
    for w, short in WHEELS:
        h, p, s, c = win["wheel_health"][w], win["ping"][w], win["spdp"][w], pb["console_clients"][short]
        resets = win["wheels_soak"][w]["resets"]
        rows.append({
            "wheel": w, "fw": "0.4.20", "window": "-".join(win["window"]), "window_s": win["window_s"],
            "resets": len(resets), "reset_reasons": " ".join(x["reset_reason"] for x in resets),
            "reset_boot_est": " ".join(x["boot_iso"] for x in resets),
            "ping_sent": p["n"], "ping_lost": p["lost"], "ping_longest_loss_run_s": p["longest_loss_run"],
            "pace_polls": h["polls"], "pace_unanswered": h["pace_unanswered"],
            "heap_min_lowest_B": g(h, "heap_min_lowest"), "heap_free_low_B": g(h, "heap_free_low"),
            "console_sessions": c["sessions"], "console_bytes": c["bytes_total"], "console_closed_by_wheel": c["closed_by_peer"],
            "console_connect_failures": c["connect_fail"], "console_longest_hold_s": c["longest_hold_s"],
            "console_log_dropped_first_B": g(h, "console", "log_dropped")[0], "console_log_dropped_last_B": g(h, "console", "log_dropped")[-1],
            "console_log_peak_B": g(h, "console", "log_peak_max"),
            "rx_shed_at_start": g(pre, w + "_net", "net", "rx_shed"),
            "rx_shed_first_poll": g(h, "net", "rx_shed")[0], "rx_shed_last_poll": g(h, "net", "rx_shed")[-1],
            "cmd_gap_recent_max_ms": g(h, "cmd", "gap_recent_ms_max"), "cmd_gaps_wd_delta": g(h, "cmd", "gaps_wd_delta"),
            "sampler_late_pct": g(h, "sampler", "late_pct"),
            "rtps_restarts_before": g(win, "wheel_rtps_before_after", w, "before", "restarts"),
            "rtps_restarts_after": g(win, "wheel_rtps_before_after", w, "after", "restarts"),
            "announce_gaps_over_3s": g(s, "gt_3p0_s"), "announce_interval_max_s": s["max_interval_s"],
        })
    write(out, "worst_case.csv", rows)

    # Part C: restart recovery, seconds from the reset acknowledgement.
    rows = []
    for x in final["part_c"]["resets"]:
        st, o, mb = x["stages_s"], x["other_during"], x["mib_during"]
        rows.append({
            "wheel": x["wheel"], "n": x["n"], "gate_est": x["iso"], "fw": "0.4.20",
            "ping_first_loss_s": st["ping_first_loss"], "ping_back_s": st["ping_back"], "pace_back_s": st["pace_back"],
            "spdp_first_s": st["spdp_first"], "mib_unmatched_s": st["mib_unmatched"], "mib_rematched_s": st["mib_rematched"],
            "status_offline_s": st["status_offline"], "status_online_new_boot_s": st["status_online_new_boot"],
            "reset_reason_after": x["post"]["reset_reason"], "address_changed": int(x["post"]["address_changed"]),
            "other_wheel_pace_unanswered": o["unanswered"], "other_wheel_pace_polls": o["polls"],
            "other_wheel_uptime_went_back": int(o["uptime_went_back"]),
            "mib_polls_unanswered": mb["unanswered"], "mib_polls": mb["polls"],
        })
    write(out, "restart_recovery.csv", rows)

    # Part D: PACE?net of drive_left every 0.5 s across an OTA onto fw 0.4.20.
    write(out, "ota_net_poll.csv", [{"est": x["iso"], "answered": x["ok"], "rtt_ms": x.get("rtt_ms", ""),
                                     "uptime_s": x.get("uptime_s", ""), "net_rx": x.get("rx", ""),
                                     "net_rx_shed": x.get("rx_shed", ""), "net_tx": x.get("tx", ""),
                                     "matched_cmd": x.get("matched_cmd", "")} for x in final["part_d"]["1"]["net_poll"]])

    # Part B, poll by poll (10 s; a row is missing when the wheel did not answer PACE?health or PACE?net).
    rows = []
    with open(sys.argv[3]) as f:
        for line in f:
            d = json.loads(line)
            if not ("T08:44:30" <= d["iso"][10:] <= "T09:01:40"):
                continue
            for w, _ in WHEELS:
                p, h, n = d.get(w), d.get(w + "_health"), d.get(w + "_net")
                if not isinstance(p, dict) or "uptime_s" not in p:
                    continue
                rows.append({
                    "est": d["iso"], "wheel": w, "uptime_s": p["uptime_s"], "reset_reason": p.get("reset_reason", ""),
                    "heap_free_B": g(h, "heap", "free"), "heap_min_B": g(h, "heap", "min"),
                    "console_log_dropped_B": g(h, "console", "log_dropped"), "console_log_peak_B": g(h, "console", "log_peak"),
                    "cmd_gaps_wd": g(h, "cmd", "gaps_wd"), "cmd_gap_recent_ms": g(h, "cmd", "gap_recent_ms"),
                    "drive_state": g(h, "drive", "state"), "drive_fault": g(h, "drive", "fault"),
                    "net_rx_shed": g(n, "net", "rx_shed"), "rtps_matched_cmd": g(n, "rtps", "matched_cmd"),
                    "rtps_restarts": p.get("rtps_restarts", ""), "rtps_rebuilds": p.get("rtps_rebuilds", ""),
                })
    write(out, "worst_case_poll.csv", rows)
    print("ok: %d suite rows, %d worst-case poll rows" % (len(suite), len(rows)))


if __name__ == "__main__":
    main()
