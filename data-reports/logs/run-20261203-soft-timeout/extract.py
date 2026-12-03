#!/usr/bin/env python3
"""Writes wheels_2s.csv from the chair observer's PACE?health log (one JSON line per reply, every 2 s per wheel).

    extract.py <pace_raw.jsonl> [this directory]
"""
import csv, json, os, sys
D = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(os.path.abspath(__file__))
cols = ["est", "wheel", "version", "state", "fault", "gap_recent_ms", "gaps_wd", "wd_trips", "age_max_armed_ms", "soft", "recovered", "hard", "soft_max_ms"]
with open(os.path.join(D, "wheels_2s.csv"), "w", newline="") as out:
    w = csv.writer(out); w.writerow(cols)
    for line in open(sys.argv[1]):
        try: r = json.loads(line)
        except ValueError: continue
        h = r.get("reply") or {}
        if h.get("reply") != "health" or r.get("iso", "") < "2026-12-03T12:30": continue
        d, c = h.get("drive", {}), h.get("cmd", {})
        w.writerow([r["iso"][:19], r["label"], h.get("version"), d.get("state"), d.get("fault"), c.get("gap_recent_ms"), c.get("gaps_wd"),
                    c.get("wd_trips"), c.get("age_max_armed_ms"), c.get("soft", ""), c.get("recovered", ""), c.get("hard", ""), c.get("soft_max_ms", "")])
