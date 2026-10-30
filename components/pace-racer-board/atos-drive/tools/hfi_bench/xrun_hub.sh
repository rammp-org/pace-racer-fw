#!/bin/bash
# xrun_hub.sh <rpm> [out.npz] : hub20 HFI-driven low-speed run with the bench-validated config (2026-10-30).
# Needs the fixes in firmware: 'hrej' auto (glitch rejector) and 'ecc' set (encoder eccentricity; the guard and
# seed compare against the corrected encoder). Speed loop: 'sg 0.08 0.5' (boot default 0.25 0.5 doubles the wheel
# speed ripple and lost lock at breakaway in 1 of 4 starts; 0.04 0.3 and 'xsl' were no better). Observer: plain PLL
# hrtg 150 7500, matched P/N filters 0.2. Guard 60 deg. 10.5 s capture (cap mode 5), motor stopped before the dump.
# Summarize with: xrun_summary.py out.npz
rpm=${1:?rpm}; out=${2:-/tmp/hfi/xrun_hub_${rpm}.npz}
cd "$(dirname "$0")"
exec /tmp/hfi/venv/bin/python hrt_run.py "$out" 70 3000 'hguard 60' 'hseed enc' 'hrej -1' 'xsl 0' 'sg 0.08 0.5' \
  'hrtg 150 7500 0.2 0 0.2 20' 'th 0' 'id 0.10' 'iq 0.107' 'hrt 5 -0.0062 -0.0091 173.4@2' CHECKSEED ARM@0.1 \
  "xrun 3 $rpm 2 30@10.6"
