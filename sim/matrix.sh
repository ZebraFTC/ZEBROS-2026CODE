#!/usr/bin/env bash
# Sim test matrix for STRATEGY.md. Build first with: bash run_sim.sh   (needs 2+ minutes)
mkdir -p "${OUT:-out}"
# Runs every auto under every scenario, same seeds. Output: ${OUT:-out}/<auto>__<scenario>.json
B="${TMPDIR:-/tmp}/zebros-sim-build/classes"
OUT=${OUT:-out}; mkdir -p $OUT
N=${N:-400}
FIX="sim.aimStartAtCell=true sim.startX=-52 sim.startY=10"
declare -A AUTOS=(
  [v4_claude]="sim.auto=v4 auto.PROFILE=claude"
  [v4_chatgpt]="sim.auto=v4 auto.PROFILE=chatgpt"
  [autored]="sim.auto=autored sim.idealRpm=3000"
  [v3]="sim.auto=v3"
  [v3_flap_as_v3_assumed]="sim.auto=v3 sim.flapOpenLow=false"
  [odo_skeleton]="sim.auto=odo"
)
declare -A SCEN=(
  [base]=""
  [rough]="sim.startPosErrIn=2 sim.startHeadingErrDeg=5 sim.frameDropProb=0.4 sim.latencyMaxMs=250 sim.feedJamProb=0.1"
  [no_camera]="sim.limelightPresent=false"
  [heavy_strafe]="sim.strafeStall=0.4"
  [encoders_dead]="sim.driveEncodersWork=false"
  [tip_needs_4]="sim.ballsToTip=4"
  [blue]="sim.red=false"
)
jobs=()
for a in "${!AUTOS[@]}"; do for s in "${!SCEN[@]}"; do
  [ "$a" = autored ] && [ "$s" = blue ] && continue
  echo "java -cp $B zsim.Runner mc $OUT/${a}__${s}.json $N $FIX ${AUTOS[$a]} ${SCEN[$s]} 2>/dev/null"
done; done | xargs -P 2 -I{} bash -c "{}"
