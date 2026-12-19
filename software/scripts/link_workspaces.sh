#!/usr/bin/env bash
# Link expected run paths; never overwrite existing workspaces. Run as robot user.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
check() {
  local target="$1" dest="$2"
  if [[ -e "$dest" || -L "$dest" ]]; then
    if [[ -L "$dest" ]] && [[ "$(realpath -- "$dest")" == "$target" ]]; then return; fi
    printf 'Existing path %s; move/backup or integrate manually. No overwrite.\n' "$dest" >&2
    exit 1
  fi
}
check "$root/software/mbot_ros2_ws" "$HOME/mbot_ws/src"
check "$root/software/mbot_ros_labs" "$HOME/mbot_ros_labs"
mkdir -p "$HOME/mbot_ws"
link() { [[ -L "$2" ]] || ln -s -- "$1" "$2"; }
link "$root/software/mbot_ros2_ws" "$HOME/mbot_ws/src"
link "$root/software/mbot_ros_labs" "$HOME/mbot_ros_labs"
printf 'Workspace paths ready:\n%s\n%s\n' "$HOME/mbot_ws/src" "$HOME/mbot_ros_labs"
