#!/usr/bin/env bash
# Sim test matrix for STRATEGY.md. Build first with: bash run_sim.sh   (needs 2+ minutes)
mkdir -p "${OUT:-out}"
B="${TMPDIR:-/tmp}/zebros-sim-build/classes"; OUT=${OUT:-out}; N=${N:-400}
FIX="sim.aimStartAtCell=true sim.startX=-52 sim.startY=10"
HARD="sim.startPosErrIn=2 sim.startHeadingErrDeg=5 sim.frameDropProb=0.4 sim.latencyMaxMs=250 sim.feedJamProb=0.1 sim.shotTolIn=3 sim.speedTolPct=4 sim.flyTauMin=0.9 sim.flyTauMax=1.4 sim.ballDropMin=0.15 sim.ballDropMax=0.25"
for a in "v4_claude:sim.auto=v4 auto.PROFILE=claude" "v4_chatgpt:sim.auto=v4 auto.PROFILE=chatgpt" "odo_skeleton:sim.auto=odo" "v3_flap_as_v3_assumed:sim.auto=v3 sim.flapOpenLow=false"; do
  n=${a%%:*}; o=${a#*:}
  for s in "hard:" "hard_tip4:sim.ballsToTip=4" "hard_nocam:sim.limelightPresent=false"; do
    sn=${s%%:*}; so=${s#*:}
    echo "java -cp $B zsim.Runner mc $OUT/${n}__${sn}.json $N $FIX $o $HARD $so 2>/dev/null"
  done
done | xargs -P 2 -I{} bash -c "{}"
