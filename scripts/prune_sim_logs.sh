#!/usr/bin/env bash
# Deletes simulation logs older than a week, from the places the stack writes
# them and nowhere else:
#
#   log/<entry>                 every entry directly under log/ (a run set, an
#                               experiment, a colcon build log)
#   log/runs/<id>               every run directory
#   log/tools/<entry>           every entry of the flight tools' output (check
#                               logs, gate logs, flags, scratch)
#   external/PX4-Autopilot/build/px4_sitl_default/rootfs/<n>/log/<entry>
#                               PX4 flight logs of every instance
#
# An entry goes when nothing inside it was modified within the window. A
# directory holding a .keep file at its top level is never deleted: that is how
# recordings, journals and anything else worth more than a week are kept, in
# log/tools above all. A loose file cannot be kept; it belongs in such a directory.
# Symbolic links are left alone. Nothing outside the repository is touched,
# but for the heavy data directory when the host names one:
#
#   DRONE_GAZEBO_HEAVY_DATA_DIR  the directory outside the repository that
#                               holds what is too large for log/ (bags,
#                               records, datasets; /data/gazebo on the
#                               development host). Unset, nothing of it is
#                               read. A directory in it with a .keep at its
#                               top stays whole; one that holds a .keep
#                               somewhere beneath is entered; everything else
#                               goes by the same window. A bag moved there
#                               without a .keep lives a week.
#
#   ./scripts/prune_sim_logs.sh [--dry-run] [--older-than-days N] [--root DIR] [--heavy-only]
#
# --heavy-only prunes the heavy data directory and leaves the logs alone (the
# host's daily timer, which is not a simulation run).
#
# Environment: DRONE_GAZEBO_PRUNE_LOGS=false disables the pruning (the sim
# wrappers call this before every run); DRONE_GAZEBO_PRUNE_LOGS_DAYS sets the
# window, 7 by default.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
dry_run="false"
heavy_only="false"
days="${DRONE_GAZEBO_PRUNE_LOGS_DAYS:-7}"

while [[ "$#" -gt 0 ]]; do
  case "$1" in
    --dry-run) dry_run="true" ;;
    --heavy-only) heavy_only="true" ;;
    --older-than-days)
      shift
      days="${1:-}"
      ;;
    --root)
      shift
      root="$(cd "${1:-}" && pwd)"
      ;;
    -h | --help)
      sed -n '2,37p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      exit 2
      ;;
  esac
  shift
done

case "${DRONE_GAZEBO_PRUNE_LOGS:-true}" in
  0 | false | no | off)
    echo "Simulation log pruning: disabled"
    exit 0
    ;;
esac
if ! [[ "${days}" =~ ^[0-9]+$ ]] || [[ "${days}" -lt 1 ]]; then
  echo "The window must be a whole number of days, at least 1: '${days}'" >&2
  exit 2
fi

px4_root="${PX4_AUTOPILOT_DIR:-${root}/external/PX4-Autopilot}"
parents=()
if [[ "${heavy_only}" == "false" ]]; then
  parents=("${root}/log" "${root}/log/runs" "${root}/log/tools")
  for instance_log in "${px4_root}"/build/px4_sitl_default/rootfs/*/log; do
    [[ -d "${instance_log}" ]] && parents+=("${instance_log}")
  done
fi

# The heavy data directory, when the host names one: never the file system's
# root, never a directory that holds the repository.
heavy=""
if [[ -n "${DRONE_GAZEBO_HEAVY_DATA_DIR:-}" ]]; then
  if [[ ! -d "${DRONE_GAZEBO_HEAVY_DATA_DIR}" ]]; then
    echo "DRONE_GAZEBO_HEAVY_DATA_DIR is not a directory: '${DRONE_GAZEBO_HEAVY_DATA_DIR}'" >&2
    exit 2
  fi
  heavy="$(realpath -e "${DRONE_GAZEBO_HEAVY_DATA_DIR}")"
  if [[ "${heavy}" == "/" || "${root}/" == "${heavy}/"* ]]; then
    echo "DRONE_GAZEBO_HEAVY_DATA_DIR must not hold the repository: '${heavy}'" >&2
    exit 2
  fi
fi

# True when the entry is a real directory or file inside the repository whose
# contents were all last modified before the window, with no .keep on top.
prunable() {
  local entry="$1"
  local resolved
  [[ -L "${entry}" ]] && return 1
  [[ -e "${entry}" ]] || return 1
  resolved="$(realpath -e "${entry}")"
  [[ "${resolved}" == "${root}/"* ]] || return 1
  [[ "${resolved}" == "${root}/log/tools" || "${resolved}" == "${root}/log/runs" ]] && return 1
  [[ -e "${entry}/.keep" ]] && return 1
  # Any file or directory modified within the window keeps the whole entry.
  [[ -z "$(find "${entry}" -mtime "-${days}" -print -quit 2>/dev/null)" ]]
}

deleted=0
kept=0
bytes_kib=0

# Deletes one entry, or names it in a dry run.
drop() {
  local entry="$1"
  local size_kib
  size_kib="$(du -sk "${entry}" 2>/dev/null | cut -f1)"
  bytes_kib=$((bytes_kib + ${size_kib:-0}))
  deleted=$((deleted + 1))
  if [[ "${dry_run}" == "true" ]]; then
    echo "would delete ${entry#"${root}"/} (${size_kib:-0} KiB)"
  else
    rm -rf -- "${entry}"
  fi
}

for parent in "${parents[@]}"; do
  [[ -d "${parent}" ]] || continue
  for entry in "${parent}"/* "${parent}"/.[!.]*; do
    [[ -e "${entry}" || -L "${entry}" ]] || continue
    if ! prunable "${entry}"; then
      kept=$((kept + 1))
      continue
    fi
    drop "${entry}"
  done
done

# The heavy data directory: a directory with a .keep at its top stays whole,
# one with a .keep somewhere beneath is entered, a link is left alone, and
# anything else goes when nothing inside it was modified within the window.
prune_heavy() {
  local parent="$1"
  local entry
  for entry in "${parent}"/* "${parent}"/.[!.]*; do
    [[ -e "${entry}" || -L "${entry}" ]] || continue
    if [[ -L "${entry}" || -e "${entry}/.keep" ]]; then
      kept=$((kept + 1))
    elif [[ -d "${entry}" && -n "$(find "${entry}" -name .keep -print -quit 2>/dev/null)" ]]; then
      prune_heavy "${entry}"
    elif [[ -n "$(find "${entry}" -mtime "-${days}" -print -quit 2>/dev/null)" ]]; then
      kept=$((kept + 1))
    else
      drop "${entry}"
    fi
  done
}
if [[ -n "${heavy}" && ! -e "${heavy}/.keep" ]]; then
  prune_heavy "${heavy}"
fi

verb="deleted"
[[ "${dry_run}" == "true" ]] && verb="would delete"
printf 'Simulation log pruning: %s %d entries older than %d days (%.1f GB), kept %d\n' \
  "${verb}" "${deleted}" "${days}" "$(awk "BEGIN {print ${bytes_kib}/1048576}")" "${kept}"
