#!/usr/bin/env bash
# MEMROC headless demo on synthetic data with ground truth.
#   run_demo.sh          -> 100 poses, noise-free odometry (PASS/FAIL) + lambda=5 noisy odometry (informative), OpenCV baselines
#   run_demo.sh sweep    -> image count {10,25,50,100} x odometry noise lambda {0,5,10} x seeds (SEEDS, default 3)
set -uo pipefail
ROOT=/opt/memroc
BIN=$ROOT/build/MEMROC
WORK=${WORK:-/tmp/memroc}
mkdir -p "$WORK"
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-3} MEMROC_THREADS=${MEMROC_THREADS:-3}

run_one() {  # name poses lambda seed [--baseline]
  local name=$1 poses=$2 lam=$3 seed=$4; shift 4
  local d=$WORK/$name
  rm -rf "$d"
  python3 $ROOT/docker/make_synthetic.py "$d" --poses "$poses" --noise-lambda "$lam" --seed "$seed" || return 1
  local t0=$(date +%s.%N)
  "$BIN" "$d/" > "$d.log" 2>&1
  local rc=$?
  local t1=$(date +%s.%N)
  echo "[demo] $name: MEMROC exit=$rc, $(printf '%.1f' "$(echo "$t1 - $t0" | bc)") s; $(grep -o 'Camera [0-9]: process completed, [0-9]* filtered images' "$d.log" | tr '\n' ';')"
  python3 $ROOT/docker/evaluate.py "$d" "$d.log" --json "$d.json" "$@"
  return $rc
}

if [[ "${1:-}" == "sweep" ]]; then
  SEEDS=${SEEDS:-3}
  for lam in 0 5 10; do for n in 10 25 50 100; do for s in $(seq 1 "$SEEDS"); do
    run_one "n${n}_l${lam}_s${s}" "$n" "$lam" "$s" > "$WORK/n${n}_l${lam}_s${s}.eval" 2>&1
    rm -rf "$WORK/n${n}_l${lam}_s${s}"   # keep only logs/json
  done; done; done
  python3 - "$WORK" <<'PY'
import json, glob, sys, os, numpy as np
W = sys.argv[1]
print("[sweep] Joint-MEMROC / MEMROC camera-to-robot mean error: |t| per axis averaged [cm], |r| per axis averaged [deg]")
for lam in (0, 5, 10):
    for n in (10, 25, 50, 100):
        row = {}
        for f in glob.glob(f"{W}/n{n}_l{lam}_s*.json"):
            for m, v in json.load(open(f)).items():
                row.setdefault(m, []).append(v["camera-to-robot"])
        s = "  ".join(f"{m}: t={np.mean(np.array(v)[:, :3]):.2f} r={np.mean(np.array(v)[:, 3:]):.2f} (n={len(v)})" for m, v in sorted(row.items()))
        print(f"[sweep] lambda={lam:<2} images/cam={n:<3} {s}")
PY
  exit 0
fi

echo "[demo] host: $(nproc) cpus visible, OMP_NUM_THREADS=$OMP_NUM_THREADS MEMROC_THREADS=$MEMROC_THREADS"
run_one clean 100 0 0 --baseline; rc1=$?
grep -E "Best H2e MEMROC joint" -A3 "$WORK/clean.log" | head -16
run_one noisy_l5 100 5 0 --baseline; rc2=$?
python3 - "$WORK" <<'PY'
import json, sys
W = sys.argv[1]
ok = True
for name in ("clean", "noisy_l5"):
    r = json.load(open(f"{W}/{name}.json"))
    for m in ("MEMROC", "Joint-MEMROC"):
        e = r.get(m, {}).get("camera-to-robot")
        good = e is not None and max(e[:3]) < 2.0 and max(e[3:]) < 1.0
        if name == "clean":
            ok &= good
        print(f"[demo] {name:<9} {m:<13} c2r max axis error: t={max(e[:3]) if e else float('nan'):.2f} cm, r={max(e[3:]) if e else float('nan'):.2f} deg -> {'< 2 cm / 1 deg' if good else 'above 2 cm / 1 deg'}{'' if name == 'clean' else ' (informative only)'}")
print("[demo] RESULT:", "PASS" if ok else "FAIL", "(criterion: noise-free run, MEMROC and Joint-MEMROC camera-to-robot error < 2 cm and < 1 deg on every axis)")
PY
