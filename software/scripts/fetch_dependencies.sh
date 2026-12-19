#!/usr/bin/env bash
# Restore source missing from the uploaded ZIP exports; never replace existing files.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
fetch() {
  local url="$1" dest="$2" rev="$3"
  if [[ -e "$dest/.git" ]]; then
    printf 'Already present: %s (%s)\n' "$dest" "$(git -C "$dest" rev-parse HEAD)"
    return
  fi
  if [[ -e "$dest" ]] && [[ -n "$(ls -A -- "$dest")" ]]; then
    printf 'Refusing to replace nonempty path: %s\n' "$dest" >&2; return 1
  fi
  mkdir -p "$(dirname -- "$dest")"
  git clone --recurse-submodules "$url" "$dest"
  if [[ -n "$rev" ]]; then
    git -C "$dest" checkout --detach "$rev"
    git -C "$dest" submodule update --init --recursive
  fi
  printf 'Installed %s at %s\n' "$dest" "$(git -C "$dest" rev-parse HEAD)"
}
fetch https://github.com/Slamtec/sllidar_ros2.git "$root/software/mbot_ros2_ws/sllidar_ros2" "${SLLIDAR_REF:-}"
fetch https://github.com/christianrauch/camera_ros.git "$root/software/mbot_ros2_ws/camera_ros" "${CAMERA_ROS_REF:-}"
fetch https://github.com/ROBOTIS-GIT/DynamixelSDK.git "$root/software/mbot_servo_lib/lib/DynamixelSDK" "${DYNAMIXEL_REF:-}"
