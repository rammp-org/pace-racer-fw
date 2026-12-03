#!/usr/bin/env python3
"""Cut the soak logger's files and the flood run's health poll into the CSVs of this directory.

    extract.py <soak dir> <r14_poll.jsonl> [out dir]

<soak dir> holds the logger's pace.csv (PACE? on udp :5556 every 10 s),
atos.csv (one `atos` console session on tcp :5555 per wheel every 120 s),
ping.csv (1 Hz) and spdp.csv (every discovery announcement heard).
<r14_poll.jsonl> is the 5 s PACE? / PACE?health / PACE?net poll of both wheels
that ran from 03:03 to 03:16 on 2026-12-03.

Times are the chair Jetson's clock, EST. A stage's window is [t0, t0 + 60 s],
with t0 the stress runner's start time for the test plus 60 s per earlier
stage. The runner does not log stage starts, so a window is good to about 1 s.
"""
import csv
import json
import os
import sys
import time

# (test, stage, what was sent, datagrams/s to each wheel, payload B, t0 epoch, length s).
# t0 and the parameters are from the runner's r14-F.json and r14-F.out.
T4A, T4B, T5 = 1796285057.04, 1796285298.75, 1796285420.58
STAGES = [
    ("T4a", 1, "RTPS INFO_TS", 200, 200, T4A, 60),
    ("T4a", 2, "RTPS INFO_TS", 1000, 200, T4A + 60, 60),
    ("T4a", 3, "RTPS INFO_TS", 5000, 200, T4A + 120, 60),
    ("T4a", 4, "RTPS INFO_TS", 1000, 1400, T4A + 180, 60),
    ("T4b", 1, "junk", 1000, 200, T4B, 60),
    ("T4b", 2, "junk", 5000, 200, T4B + 60, 60),
    ("T5", 1, "malformed discovery, console sampler on", 160, "", T5, 302),
]
WINDOW = (1796285010.0, 1796285790.0)  # 03:03:30 to 03:16:30, the figure's span
AFTER = 1796285800.0                   # 03:16:40, both wheels on the new image
WHEELS = ("drive_left", "drive_right")
FW = {"v0.1.0-44-g462b152": "0.4.15", "v0.1.0-64-gee1963e": "0.4.19", "v0.1.0-65-g59a8236": "0.4.20"}


def iso(ep):
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(ep)) + ("%.1f" % (ep % 1))[1:]


def rows(path, keep):
    with open(path, newline="") as f:
        return [r for r in csv.DictReader(f) if r["label"] in WHEELS and keep(float(r["epoch"]))]


def write(out, name, data):
    with open(os.path.join(out, name), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(data[0].keys()))
        w.writeheader()
        w.writerows(data)


def main():
    soak, poll = sys.argv[1], sys.argv[2]
    out = sys.argv[3] if len(sys.argv) > 3 else os.path.dirname(os.path.abspath(__file__))
    os.environ["TZ"] = "America/New_York"
    time.tzset()

    recent = lambda ep: ep >= WINDOW[0] - 600  # noqa: E731
    pace = rows(os.path.join(soak, "pace.csv"), recent)
    atos = rows(os.path.join(soak, "atos.csv"), recent)
    ping = rows(os.path.join(soak, "ping.csv"), recent)
    spdp = rows(os.path.join(soak, "spdp.csv"), lambda ep: ep >= AFTER)

    # Resets: PACE? uptime going backwards; the boot is at (row time - uptime), good to 1 s.
    resets, prev = [], {}
    for r in pace:
        if r["ok"] != "1":
            continue
        w, ep, up = r["label"], float(r["epoch"]), int(r["uptime_s"])
        if w in prev and up < prev[w][1]:
            resets.append({"wheel": w, "boot": ep - up, "reason": r["reset_reason"], "version": r["version"],
                           "uptime_before_s": prev[w][1]})
        prev[w] = (ep, up)
    resets.sort(key=lambda x: x["boot"])

    def version_at(w, ep):
        v = ""
        for r in pace:
            if r["label"] == w and r["ok"] == "1" and float(r["epoch"]) <= ep:
                v = r["version"]
        return v

    # Console sessions the logger opened (see ../run-20261203-console-ring/extract.py).
    sessions = []
    for r in atos:
        ep = float(r["epoch"])
        if r["ok"] == "1":
            sessions.append({"wheel": r["label"], "opened": ep, "result": "replied"})
        elif r["note"].startswith("no #atos"):
            sessions.append({"wheel": r["label"], "opened": ep - 2.0, "result": "no reply"})

    stage_rows = []
    for test, n, what, rate, size, t0, length in STAGES:
        for w in WHEELS:
            pg = [x for x in ping if x["label"] == w and t0 <= float(x["epoch"]) < t0 + length]
            rs = [x for x in resets if x["wheel"] == w and t0 <= x["boot"] < t0 + length]
            ss = [x for x in sessions if x["wheel"] == w and t0 <= x["opened"] < t0 + length]
            stage_rows.append({
                "test": test, "stage": n, "sent": what, "datagrams_per_s": rate, "payload_B": size,
                "t0_est": iso(t0), "length_s": length, "wheel": w, "fw": FW.get(version_at(w, t0), "?"),
                "ping_sent": len(pg), "ping_lost": sum(x["ok"] != "1" for x in pg),
                "resets": len(rs), "reset_reasons": " ".join(x["reason"] for x in rs),
                "console_sessions": len(ss), "sessions_with_reply": sum(s["result"] == "replied" for s in ss),
            })
    write(out, "flood_stages.csv", stage_rows)

    in_win = lambda ep: WINDOW[0] <= ep <= WINDOW[1]  # noqa: E731
    write(out, "ping_1s.csv", [{"est": iso(float(x["epoch"])), "t_s": round(float(x["epoch"]) - T4A, 1),
                                "wheel": x["label"], "answered": 1 if x["ok"] == "1" else 0, "rtt_ms": x["rtt_ms"]}
                               for x in ping if in_win(float(x["epoch"]))])
    write(out, "wheel_resets.csv", [{"est": iso(x["boot"]), "t_s": round(x["boot"] - T4A, 1), "wheel": x["wheel"],
                                     "fw_booted": FW.get(x["version"], "?"), "reset_reason": x["reason"],
                                     "uptime_before_s": x["uptime_before_s"]}
                                    for x in resets if WINDOW[0] - 30 <= x["boot"] <= WINDOW[1]])
    write(out, "console_sessions.csv", [{"est": iso(s["opened"]), "t_s": round(s["opened"] - T4A, 1),
                                         "wheel": s["wheel"], "result": s["result"]}
                                        for s in sessions if in_win(s["opened"])])

    # drive_left on fw 0.4.20: PACE?health and PACE?net every 5 s through the floods.
    hp = []
    with open(poll) as f:
        for line in f:
            d = json.loads(line)
            h, n = d.get("drive_left_health"), d.get("drive_left_net")
            if not isinstance(h, dict) or h.get("reply") != "health":
                continue
            net = n["net"] if isinstance(n, dict) and n.get("reply") == "net" else {}
            rt = n["rtps"] if isinstance(n, dict) and n.get("reply") == "net" else {}
            hp.append({
                "est": d["iso"], "t_s": round(d["epoch"] - T4A, 1), "uptime_s": h["uptime_s"],
                "heap_free_B": h["heap"]["free"], "heap_min_B": h["heap"]["min"], "heap_largest_B": h["heap"]["largest"],
                "boots": h["boot"]["boots"], "boots_wdt": h["boot"]["wdt"], "boots_panic": h["boot"]["panic"],
                "drive_state": h["drive"]["state"], "drive_fault": h["drive"]["fault"],
                "tick_gap_max_ms": h["drive"]["tick_gap_max_ms"],
                "cmd_n": h["cmd"]["n"], "cmd_gap_max_ms": h["cmd"]["gap_max_ms"],
                "cmd_gaps_half_wd": h["cmd"]["gaps_half"], "cmd_gaps_wd": h["cmd"]["gaps_wd"],
                "cmd_seq_lost": h["cmd"]["seq_lost"], "cmd_wd_trips": h["cmd"]["wd_trips"],
                "sampler_n": h["sampler"]["n"], "sampler_late": h["sampler"]["late"],
                "sampler_isr_max_us": h["sampler"]["isr_max_us"],
                "net_rx": net.get("rx", ""), "net_rx_shed": net.get("rx_shed", ""),
                "rtps_restarts": rt.get("restarts", ""), "rtps_rebuilds": rt.get("rebuilds", ""),
                "console_log_dropped": h["console"]["log_dropped"], "console_log_peak_B": h["console"]["log_peak"],
            })
    write(out, "drive_left_health.csv", hp)

    # After the floods: both wheels on the new image, nothing sent at them but the chair's own traffic.
    after = []
    for w in WHEELS:
        pc = [r for r in pace if r["label"] == w and float(r["epoch"]) >= AFTER]
        ok = [r for r in pc if r["ok"] == "1"]
        ups = [int(r["uptime_s"]) for r in ok]
        pg = [x for x in ping if x["label"] == w and float(x["epoch"]) >= AFTER]
        at = [r for r in atos if r["label"] == w and float(r["epoch"]) >= AFTER]
        atok = [r for r in at if r["ok"] == "1"]
        sp = [float(r["epoch"]) for r in spdp if r["label"] == w]
        gaps = [b - a for a, b in zip(sp, sp[1:])]
        col = lambda k: [int(r[k]) for r in atok]  # noqa: E731
        after.append({
            "wheel": w, "fw": " ".join(sorted({FW.get(r["version"], "?") for r in ok})),
            "from_est": iso(float(pc[0]["epoch"])), "to_est": iso(float(pc[-1]["epoch"])),
            "hours": round((float(pc[-1]["epoch"]) - float(pc[0]["epoch"])) / 3600, 2),
            "pace_polls": len(pc), "pace_answered": len(ok),
            "resets": sum(b < a for a, b in zip(ups, ups[1:])), "uptime_first_s": ups[0], "uptime_last_s": ups[-1],
            "ping_sent": len(pg), "ping_lost": sum(x["ok"] != "1" for x in pg),
            "console_sessions": len(at), "sessions_with_reply": len(atok),
            "heap_min_first_B": col("heap_min")[0], "heap_min_last_B": col("heap_min")[-1],
            "heap_free_min_B": min(col("heap_free")), "heap_free_max_B": max(col("heap_free")),
            "stack_marks_changed": sum(len(set(col(k))) > 1 for k in at[0] if k.startswith("stk_")),
            "rtps_restarts_first": col("restarts")[0], "rtps_restarts_last": col("restarts")[-1],
            "rtps_tx_fail_last": col("tx_fail")[-1],
            "spdp_heard": len(sp), "spdp_interval_max_s": round(max(gaps), 2),
        })
    write(out, "after_floods.csv", after)
    print("ok: %d stage rows, %d health rows; logs end %s" % (len(stage_rows), len(hp), after[0]["to_est"]))


if __name__ == "__main__":
    main()
