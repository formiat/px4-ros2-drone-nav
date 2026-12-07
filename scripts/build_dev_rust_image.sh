#!/usr/bin/env bash
# The Rust layer over the development image (docker/Dockerfile.rust, roadmap item 56) as
# drone-gazebo-dev-rust:latest. BASE names the image it stands on (the CI builds its own).
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

docker build \
  --file "${repo_root}/docker/Dockerfile.rust" \
  --build-arg "BASE=${BASE:-drone-gazebo-dev:latest}" \
  --tag drone-gazebo-dev-rust:latest \
  "${repo_root}/docker"
