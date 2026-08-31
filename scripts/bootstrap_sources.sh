#!/usr/bin/env bash
# Fetch the upstream source trees without modifying any existing checkout.
set -euo pipefail

workspace_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source_dir="$workspace_dir/src"
px4_dir="$workspace_dir/PX4-Autopilot"

require_command() { command -v "$1" >/dev/null || { echo "Missing command: $1" >&2; exit 1; }; }
require_command git

clone_if_missing() {
  local url=$1 destination=$2 branch=$3
  if [[ -e "$destination/.git" ]]; then
    echo "Keeping existing checkout: $destination"
  elif [[ -f "$destination/README.md" ]] && [[ $(find "$destination" -mindepth 1 -maxdepth 1 | wc -l) -eq 1 ]]; then
    # This workspace ships one-file placeholders so its intended tree is visible.
    rm -f "$destination/README.md"
    rmdir "$destination"
    git clone --branch "$branch" --depth 1 "$url" "$destination"
  elif [[ -e "$destination" && -n "$(ls -A "$destination")" ]]; then
    echo "Refusing to overwrite non-empty directory: $destination" >&2
    exit 1
  else
    rm -rf "$destination"
    git clone --branch "$branch" --depth 1 "$url" "$destination"
  fi
}

clone_if_missing https://github.com/PX4/PX4-Autopilot.git "$px4_dir" v1.16.0
clone_if_missing https://github.com/PX4/px4_msgs.git "$source_dir/px4_msgs" release/1.16
if [[ -d "$px4_dir/.git" ]]; then
  git -C "$px4_dir" submodule update --init --recursive
fi

# ORB_SLAM3 is not cloned/built here. The plain upstream library needs
# Pangolin and builds ~40 unused example executables alongside the library,
# both of which are unnecessarily heavy on modest hardware. This workspace
# instead vendors a pre-built, Pangolin-free ORB_SLAM3 fork directly under
# src/ORB_SLAM3_prebuilt/ (headers, Vocabulary, and lib/*.so committed as
# binary artifacts) — see the README's "ORB-SLAM3 library" section for how
# to repopulate it if that directory is ever missing.

echo 'Sources are present. Run PX4-Autopilot/Tools/setup/ubuntu.sh for PX4 prerequisites, then build this ROS workspace.'
