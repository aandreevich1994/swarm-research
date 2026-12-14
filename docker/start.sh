#!/usr/bin/env bash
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

gz sim -r -v 3 "$world_file" &
gz_pid=$!
cleanup() {
  kill "$gz_pid" 2>/dev/null || true
  wait "$gz_pid" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

for attempt in $(seq 1 90); do
  if ! kill -0 "$gz_pid" 2>/dev/null; then
    echo 'ERROR: Gazebo exited before PX4 started' >&2
    exit 1
  fi
  if gz service -l 2>/dev/null | grep -Fxq "/world/${PX4_GZ_WORLD}/create"; then
    break
  fi
  sleep 2
done
if ! gz service -l 2>/dev/null | grep -Fxq "/world/${PX4_GZ_WORLD}/create"; then
  echo 'ERROR: Gazebo world not available' >&2
  exit 1
fi

# SITL-only headless arming policy. Do not copy to a physical aircraft.
# Keep EKF/sensor checks and the separate Offboard-loss protections active.
# PX4 modules become available only after the PX4 process has initialized.
(
  param_bin=/opt/PX4-Autopilot/build/px4_sitl_default/bin/px4-param
  for attempt in $(seq 1 90); do
    sleep 2
    if "$param_bin" show NAV_DLL_ACT >/dev/null 2>&1; then
      if "$param_bin" set NAV_DLL_ACT 0 && "$param_bin" set COM_RC_IN_MODE 4; then
        echo 'SWARM SITL: headless arming policy applied (NAV_DLL_ACT=0, COM_RC_IN_MODE=4)'
        "$param_bin" show NAV_DLL_ACT
        "$param_bin" show COM_RC_IN_MODE
        exit 0
      fi
    fi
  done
  echo 'WARNING: SITL headless arming policy not applied; check PX4 parameters' >&2
) &

# The additional MAVLink GCS endpoint is configured after PX4 initialization.
# Use host.docker.internal rather than a hard-coded Docker Desktop gateway IP.
(
  host_ip="$(getent ahostsv4 host.docker.internal | awk 'NR==1 {print $1}')"
  if [[ -z "$host_ip" ]]; then
    echo 'WARNING: host.docker.internal not found; QGroundControl auto-link disabled' >&2
    exit 0
  fi
  for attempt in $(seq 1 45); do
    sleep 3
    if /opt/PX4-Autopilot/build/px4_sitl_default/bin/px4-mavlink start \
      -u 14557 -o 14550 -t "$host_ip" -r 100000; then
      echo "MAVLink GCS endpoint configured: ${host_ip}:14550 (local UDP 14557)"
      exit 0
    fi
  done
  echo 'WARNING: Could not start QGroundControl MAVLink endpoint' >&2
) &

cd /opt/PX4-Autopilot
exec ./build/px4_sitl_default/bin/px4
