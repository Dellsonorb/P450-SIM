#!/usr/bin/env bash
# Prepare pinned source dependencies without upgrading the host OS or ROS.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
APPLY=false
INSTALL_ROSDEPS=false
OPTIONAL_SUBMODULES=false

usage() {
  printf 'usage: %s [--apply] [--install-rosdeps] [--with-optional-submodules]\n' "$0"
  printf 'default is a read-only plan; --apply fetches pinned source dependencies.\n'
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --apply) APPLY=true; shift ;;
    --install-rosdeps) INSTALL_ROSDEPS=true; shift ;;
    --with-optional-submodules) OPTIONAL_SUBMODULES=true; shift ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done

PX4_ROOT="${P450_PX4_ROOT:-${REPO_ROOT}/.external/px4}"
PX4_URL="https://gitee.com/amovlab/prometheus_px4.git"
PX4_COMMIT="713814f4eea5990e49dd776a38a36ad53e171f60"
GROUND_VENDOR="${REPO_ROOT}/Ground/src/third_party"
PX4_APT_PACKAGES=(python3-toml)

printf 'Repository: %s\nPX4: %s\nGround vendor: %s\n' \
  "${REPO_ROOT}" "${PX4_ROOT}" "${GROUND_VENDOR}"
if [[ "${APPLY}" != true ]]; then
  [[ "${OPTIONAL_SUBMODULES}" == true ]] && \
    printf 'PLAN initialize optional Prometheus submodules\n'
  printf 'PLAN clone/checkout PX4 %s\n' "${PX4_COMMIT}"
  printf 'PLAN vcs import Ground dependencies from Ground/upstream.repos\n'
  if [[ "${INSTALL_ROSDEPS}" == true ]]; then
    printf 'PLAN apt install (no upgrade): %s\n' "${PX4_APT_PACKAGES[*]}"
    printf 'PLAN rosdep install (may invoke apt/sudo; no upgrade)\n'
  fi
  exit 0
fi

if [[ "${OPTIONAL_SUBMODULES}" == true ]]; then
  GIT_TERMINAL_PROMPT=0 git -C "${REPO_ROOT}" submodule update --init --recursive
fi
mkdir -p "$(dirname "${PX4_ROOT}")"
if [[ ! -e "${PX4_ROOT}/.git" ]]; then
  GIT_TERMINAL_PROMPT=0 git clone "${PX4_URL}" "${PX4_ROOT}"
fi
GIT_TERMINAL_PROMPT=0 git -C "${PX4_ROOT}" fetch --tags origin
git -C "${PX4_ROOT}" checkout --detach "${PX4_COMMIT}"
GIT_TERMINAL_PROMPT=0 git -C "${PX4_ROOT}" submodule update --init --recursive

command -v vcs >/dev/null || {
  printf 'ERROR vcs is required (Ubuntu package: python3-vcstool).\n' >&2
  exit 2
}
mkdir -p "${GROUND_VENDOR}"
vcs import --recursive "${GROUND_VENDOR}" \
  < "${REPO_ROOT}/Ground/upstream.repos"

if [[ "${INSTALL_ROSDEPS}" == true ]]; then
  command -v rosdep >/dev/null || {
    printf 'ERROR rosdep is required before --install-rosdeps.\n' >&2
    exit 2
  }
  printf 'NOTICE rosdep may request sudo for missing apt packages; no upgrade is run.\n'
  sudo apt-get install --no-install-recommends -y "${PX4_APT_PACKAGES[@]}"
  source /opt/ros/noetic/setup.bash
  rosdep install --from-paths \
    "${REPO_ROOT}/Modules" "${REPO_ROOT}/Simulator" "${REPO_ROOT}/Ground/src" \
    --ignore-src --rosdistro noetic -r -y
fi

printf 'Bootstrap complete. Run Scripts/verify_environment.py next.\n'
