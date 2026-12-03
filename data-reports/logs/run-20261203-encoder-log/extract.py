#!/usr/bin/env python3
"""Cuts the day's poll logs into the CSVs of this directory.

    extract.py <dir with r1_poll.jsonl, r2_poll.jsonl, h_poll.jsonl, r2_con_right.raw> [this directory]

The raw logs are not in the repo. r1/r2_poll: PACE?, PACE?health, PACE?net to drive_right once a
second; h_poll: the same to both wheels every 2 s; r2_con_right.raw: a listen-only console session
(tcp :5555, nothing sent) on drive_right while it ran the test image with the fix.
"""
import csv
import json
import os
import re
import sys

SRC = sys.argv[1]
D = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(os.path.abspath(__file__))
DAY = "2026-12-03T"


def load(name):
    return [json.loads(line) for line in open(os.path.join(SRC, name)) if line.strip()]


def flat(r):
    p, h, n = r.get("pace") or {}, r.get("health") or {}, r.get("net") or {}
    ok = "uptime_s" in p
    d, c, b, s = h.get("drive") or {}, h.get("cmd") or {}, h.get("boot") or {}, h.get("sampler") or {}
    return {
        "est": DAY + r["iso"], "wheel": r["wheel"], "answered": int(ok), "version": p.get("version", ""),
        "partition": p.get("partition", ""), "pending_verify": p.get("pending_verify", ""),
        "uptime_s": p.get("uptime_s", ""), "reset_reason": p.get("reset_reason", ""),
        "boots": b.get("boots", ""), "boot_sw": b.get("sw", ""), "boot_wdt": b.get("wdt", ""),
        "boot_panic": b.get("panic", ""), "state": d.get("state", ""), "mode": d.get("mode", ""),
        "fault": d.get("fault", ""), "tick_gap_max_ms": d.get("tick_gap_max_ms", ""),
        "cmd_n": c.get("n", ""), "cmd_gap_max_ms": c.get("gap_max_ms", ""), "cmd_gaps_wd": c.get("gaps_wd", ""),
        "age_max_armed_ms": c.get("age_max_armed_ms", ""), "wd_trips": c.get("wd_trips", ""),
        "heap_free": (h.get("heap") or {}).get("free", ""), "heap_min": (h.get("heap") or {}).get("min", ""),
        "sampler_n": s.get("n", ""), "sampler_late": s.get("late", ""), "isr_max_us": s.get("isr_max_us", ""),
        "uart_dropped": (h.get("console") or {}).get("uart_dropped", ""),
        "rx_shed": (n.get("net") or {}).get("rx_shed", ""),
        "rtps_restarts": (n.get("rtps") or {}).get("restarts", ""),
    }


def write(name, rows):
    with open(os.path.join(D, name), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(name, len(rows))


# 1. drive_right through the reproduction (R1), the fixed test image (R2) and the final image
seen, rows = set(), []
for r in load("r1_poll.jsonl") + load("r2_poll.jsonl"):
    x = flat(r)
    if x["est"] not in seen:
        seen.add(x["est"])
        rows.append(x)
rows.sort(key=lambda x: x["est"])
write("drive_right_1s.csv", rows)

# 2. both wheels on the final image, 2 s poll (ends when the poll was stopped)
write("both_wheels_2s.csv", [flat(r) for r in load("h_poll.jsonl")])

# 3. the rate-limited warning as the console showed it
raw = open(os.path.join(SRC, "r2_con_right.raw"), "rb").read()
text = re.sub(rb"[^\x20-\x7e\n]", b"", raw).decode()
lines = re.findall(r"\[Mt6701/W\]\[([0-9.]+)\]: (CRC mismatch: got 0x[0-9a-f]+, expected 0x[0-9a-f]+)", text)
write("console_warnings.csv", [{"uptime_s": t, "line": m} for t, m in lines])
