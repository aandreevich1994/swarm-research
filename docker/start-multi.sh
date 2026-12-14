#!/usr/bin/env bash
# EXPERIMENTAL multi vehicle SITL. Do not use with a physical drone.
set -euo pipefail
export GZ_SIM_RESOURCE_PATH="/opt/PX4-Autopilot/Tools/simulation/gz/models:/opt/PX4-Autopilot/Tools/simulation/gz/worlds:${GZ_SIM_RESOURCE_PATH:-}"
export PX4_GZ_STANDALONE=1
export PX4_GZ_WORLD="${SWARM_WORLD:-swarm_test}"
case "$PX4_GZ_WORLD" in
  swarm_test) world_file=/workspace/worlds/test_world.sdf ;;
  swarm_field) world_file=/workspace/swarm_field/world.sdf ;;
  *) echo 'ERROR: unsupported SWARM_WORLD' >&2; exit 1 ;;
esac
[[ -r "$world_file" ]] || { echo "ERROR: missing $world_file" >&2; exit 1; }
export PX4_SYS_AUTOSTART=4001
export PX4_SIM_MODEL=gz_x500
camera_world=''
camera_models=''
if [[ "${SWARM_ARUCO_CAMERAS:-0}" == 1 ]]; then
  export PX4_SYS_AUTOSTART=4014
  export PX4_SIM_MODEL=gz_x500_mono_cam_down
  [[ -r /opt/PX4-Autopilot/Tools/simulation/gz/models/x500_mono_cam_down/model.sdf ]] || {
    echo 'ERROR: PX4 model x500_mono_cam_down is missing' >&2
    exit 1
  }
  # Mount the downward lens below the body and render only frames used by the detector.
  camera_models=$(mktemp -d)
  model_dir=/opt/PX4-Autopilot/Tools/simulation/gz/models
  cp -r "$model_dir/mono_cam" "$model_dir/x500_mono_cam_down" "$camera_models/"
  sed -i -e 's|<width>1280</width>|<width>480</width>|' -e 's|<height>960</height>|<height>360</height>|' -e 's|<update_rate>30</update_rate>|<update_rate>5</update_rate>|' "$camera_models/mono_cam/model.sdf"
  sed -i 's|0 0 .10 0 1.5707 0|0 0 -0.08 0 1.5707 0|' "$camera_models/x500_mono_cam_down/model.sdf"
  export GZ_SIM_RESOURCE_PATH="$camera_models:$GZ_SIM_RESOURCE_PATH"
  python3 - "$camera_models/mono_cam/model.sdf" <<'PY'
import copy
import sys
import xml.etree.ElementTree as ET
model = ET.parse(sys.argv[1])
link = model.find('.//link')
side = copy.deepcopy(link.find('sensor'))
side.set('name', 'side_imager')
side.find('pose').text = '0 0.08 0 -1.570796 0 1.570796'
link.append(side)
model.write(sys.argv[1], encoding='utf-8')
PY
fi
# SITL ONLY: autonomous simulation without a ground station / RC controller.
# PX4's airframe startup configuration can override PX4_PARAM_* environment
# defaults. Apply these again after each PX4 instance has fully initialized.
export PX4_PARAM_NAV_DLL_ACT=0
export PX4_PARAM_COM_RC_IN_MODE=4

PX4_PARAM_BIN=/opt/PX4-Autopilot/build/px4_sitl_default/bin/px4-param
apply_sitl_params() {
  local index="$1" attempt output
  for attempt in $(seq 1 30); do
    # The PX4 CLI server may not be ready directly after process creation.
    if "$PX4_PARAM_BIN" --instance "$index" set NAV_DLL_ACT 0 >/dev/null 2>&1 &&
       "$PX4_PARAM_BIN" --instance "$index" set COM_RC_IN_MODE 4 >/dev/null 2>&1; then
      output=$("$PX4_PARAM_BIN" --instance "$index" show NAV_DLL_ACT 2>&1) || output=''
      if [[ "$output" =~ NAV_DLL_ACT[^:]*:[[:space:]]*0([[:space:]]|$) ]]; then
        output=$("$PX4_PARAM_BIN" --instance "$index" show COM_RC_IN_MODE 2>&1) || output=''
        if [[ "$output" =~ COM_RC_IN_MODE[^:]*:[[:space:]]*4([[:space:]]|$) ]]; then
          echo "SWARM: PX4 instance $index SITL params confirmed: NAV_DLL_ACT=0 COM_RC_IN_MODE=4"
          return 0
        fi
      fi
    fi
    sleep 1
  done
  echo "ERROR: could not apply required SITL parameters to PX4 instance $index" >&2
  "$PX4_PARAM_BIN" --instance "$index" show NAV_DLL_ACT >&2 || true
  "$PX4_PARAM_BIN" --instance "$index" show COM_RC_IN_MODE >&2 || true
  return 1
}

# Fail early rather than silently starting an incompatible fleet. Script-generated,
# tab-separated coordinates; no config data is evaluated as shell code.
mapfile -t spawn_rows < <(python3 - <<'PY'
import json, math, sys, os
from pathlib import Path
p=Path('/workspace/fleets/default.json')
try:
    data=json.loads(os.environ.get('SWARM_FLEET_CONFIG') or p.read_text(encoding='utf-8'))
    agents=data['agents']
    assert data.get('version')==1 and data.get('world') in ('swarm_test', os.environ.get('PX4_GZ_WORLD','swarm_test'))
    assert 1<=len(agents)<=5
    seen=set()
    for a in agents:
        assert a['vehicle']=='px4_x500'
        assert a['id'] not in seen
        seen.add(a['id'])
        assert len(a['spawn'])==3 and all(isinstance(n,(int,float)) and math.isfinite(n) and abs(n)<10000 for n in a['spawn'])
    for i,a in enumerate(agents):
        for b in agents[:i]:
            assert math.dist(a['spawn'][:2],b['spawn'][:2])>=2
    print('\n'.join(f"{i}\t{a['id']}\t{a['spawn'][0]}\t{a['spawn'][1]}\t{a['spawn'][2]}" for i,a in enumerate(agents)))
except Exception as exc:
    print('Invalid fleet for multi launcher: '+str(exc),file=sys.stderr)
    sys.exit(1)
PY
)
if ((${#spawn_rows[@]} == 0)); then
  echo 'ERROR: no valid agents in fleet' >&2
  exit 1
fi

pids=()
cleanup() {
  for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
  if [[ -n "${gz_pid:-}" ]]; then kill "$gz_pid" 2>/dev/null || true; fi
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
  if [[ -n "${gz_pid:-}" ]]; then wait "$gz_pid" 2>/dev/null || true; fi
  if [[ -n "$camera_world" ]]; then rm -f "$camera_world"; fi
  if [[ -n "$camera_models" ]]; then rm -rf -- "$camera_models"; fi
}
trap cleanup EXIT INT TERM

if [[ "${SWARM_ARUCO_CAMERAS:-0}" == 1 ]] && ! grep -q 'gz::sim::systems::Sensors' "$world_file"; then
  camera_world=$(mktemp --suffix=.sdf)
  sed '/<world name=/a\    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>' "$world_file" > "$camera_world"
  world_file="$camera_world"
fi
gz_options=()
if [[ "${SWARM_HEADLESS:-0}" == 1 ]]; then
  gz_options=(-s --headless-rendering)
  unset GALLIUM_DRIVER
  export LIBGL_ALWAYS_SOFTWARE=1
fi
gz sim "${gz_options[@]}" --seed "${SWARM_SIM_SEED:-42}" -r -v 3 "$world_file" &
gz_pid=$!
for attempt in $(seq 1 90); do
  if ! kill -0 "$gz_pid" 2>/dev/null; then
    echo 'ERROR: Gazebo exited' >&2
    exit 1
  fi
  if gz service -l 2>/dev/null | grep -Fxq "/world/${PX4_GZ_WORLD}/create"; then break; fi
  sleep 2
done
if ! gz service -l 2>/dev/null | grep -Fxq "/world/${PX4_GZ_WORLD}/create"; then
  echo 'ERROR: Gazebo world unavailable' >&2
  exit 1
fi

cd /opt/PX4-Autopilot
for entry in "${spawn_rows[@]}"; do
  IFS=$'\t' read -r index agent_id x y z <<< "$entry"
  echo "SWARM: spawning PX4 instance ${index}, ${agent_id} at (${x}, ${y}, ${z})"
  # Namespaces are deliberately explicit including instance zero.
  PX4_UXRCE_DDS_NS="$agent_id" PX4_GZ_MODEL_POSE="${x},${y},${z},0,0,0" \
    ./build/px4_sitl_default/bin/px4 -d -i "$index" &
  pids+=("$!")
  sleep 3
  apply_sitl_params "$index"
done

echo "SWARM: started ${#pids[@]} PX4 processes; check /drone_X/fmu/out topics"
# Fleet hover missions use the namespaced v0.5 runner. Legacy v1 runner remains single-only.
while true; do
  if ! kill -0 "$gz_pid" 2>/dev/null; then echo 'ERROR: Gazebo stopped' >&2; exit 1; fi
  for pid in "${pids[@]}"; do
    if ! kill -0 "$pid" 2>/dev/null; then
      echo "ERROR: PX4 process ${pid} exited" >&2; exit 1
    fi
  done
  sleep 3
done
