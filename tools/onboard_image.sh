#!/usr/bin/env bash
# onboard_image.sh [--arm64] [--image-only|--tests-only]: roadmap item 27 block 2 (steps 1 to 3). Builds the onboard stage of
# docker/Dockerfile (no Gazebo; CUDA 13 on amd64, none on arm64, which gets CUDA from JetPack) as
# drone-gazebo-onboard:<arch>, then builds the package in it from the mounted workspace with
# -DDRONE_CITY_NAV_ENABLE_SIMULATION=OFF into build-onboard-<arch>/ and runs its unit tests (the CUDA MPPI tests only
# with the host's GPU, --gpus all, on amd64). arm64 runs under qemu-user-static (apt: qemu-user-static
# binfmt-support) through docker buildx, which is slow: hours for the package; ONBOARD_CPUSET confines the package's
# build and tests to those host CPUs (a build beside flights on the flight's set, specification A4). Logs: log/tools/board/.
# The flight supervisor (roadmap item 44) is a Rust package: its toolchain is docker/Dockerfile.rust's layer over the
# onboard image, drone-gazebo-onboard-rust:<arch>, built in every mode (--tests-only leaves the image under it
# alone), and the package's build and tests run in it.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
arch=amd64; platform=linux/amd64; cuda=on; tests_only=false; image_only=false
for argument in "$@"; do
  case "${argument}" in
    --arm64) arch=arm64; platform=linux/arm64; cuda=off ;;
    --tests-only) tests_only=true ;;
    --image-only) image_only=true ;;
    *) echo "unknown argument ${argument}" >&2; exit 2 ;;
  esac
done
image="drone-gazebo-onboard:${arch}"
rust_image="drone-gazebo-onboard-rust:${arch}"
mkdir -p log/tools/board; touch log/tools/board/.keep
log="log/tools/board/onboard_${arch}.log"
echo "== onboard image ${image} start $(date -u +%H:%M:%S) commit $(git rev-parse --short HEAD)" | tee -a "${log}"
if [[ "${tests_only}" == false ]]; then
  docker buildx build --load --platform "${platform}" --target onboard --build-arg "CUDA=${cuda}" \
    --file docker/Dockerfile --tag "${image}" . 2>&1 | tail -5 | tee -a "${log}"
  echo "== image built $(date -u +%H:%M:%S): $(docker image inspect "${image}" --format '{{.Architecture}} {{.Size}}')" | tee -a "${log}"
fi
# The daemon's own builder: it sees the image built above, which a container builder does not.
BUILDX_BUILDER=default docker buildx build --load --platform "${platform}" --build-arg "BASE=${image}" \
  --file docker/Dockerfile.rust --tag "${rust_image}" docker 2>&1 | tail -5 | tee -a "${log}"
echo "== Rust layer built $(date -u +%H:%M:%S): $(docker image inspect "${rust_image}" --format '{{.Architecture}} {{.Size}}')" | tee -a "${log}"
if [[ "${image_only}" == true ]]; then exit 0; fi
cpuset=(); [[ -n "${ONBOARD_CPUSET:-}" ]] && cpuset=(--cpuset-cpus "${ONBOARD_CPUSET}")
gpus=(); [[ "${arch}" == amd64 ]] && gpus=(--gpus all)
cuda_mppi=ON; [[ "${cuda}" == off ]] && cuda_mppi=OFF
# The onboard image carries none of the dev image's message crates of the old generator, so cargo there drops
# their unused patch entries from the supervisor's lock file; the checkout's lock is put back as it was.
kept_lock="$(mktemp)"; cp flight_supervisor/Cargo.lock "${kept_lock}"
trap 'cp "${kept_lock}" flight_supervisor/Cargo.lock; rm -f "${kept_lock}"' EXIT
# A home the caller may write: without one (a user the image does not know, GitHub's runner) ROS cannot open its log
# directory and every test that starts a node fails in its fixture.
docker run --rm --platform "${platform}" "${gpus[@]}" "${cpuset[@]}" --user "$(id -u):$(id -g)" --env HOME=/tmp \
  --volume "$(pwd):/workspace" --workdir /workspace "${rust_image}" bash -c "
    set -eo pipefail
    source /opt/ros/jazzy/setup.bash; source /opt/px4_msgs_ws/install/setup.bash
    source /opt/ros_rust/local_setup.bash
    set -u
    export CARGO_HOME=/workspace/build-onboard-${arch}/cargo-home
    cargo_jobs=\$(nproc --ignore=2)
    echo \"== build start \$(date -u +%H:%M:%S) on \$(uname -m) nproc \$(nproc)\"
    # The library first, on its own: the package's options passed to it are a CMake warning (unused variables).
    # A build that fails says why: colcon keeps a package's errors in its log, and the three lines of its summary
    # do not carry them (the arm64 run of 2026-12-22 read \"1 package failed: px4_ros2_cpp\" and no more).
    built() {
      \"\$@\" --event-handlers console_direct- 2>&1 | tail -3 ||
        { tail -n 60 log/tools/board/colcon-${arch}/latest_build/*/stderr.log; exit 1; }
    }
    built colcon --log-base log/tools/board/colcon-${arch} build --packages-select px4_ros2_cpp \
      --build-base build-onboard-${arch} --install-base install-onboard-${arch}
    built colcon --log-base log/tools/board/colcon-${arch} build --packages-select drone_city_nav \
      --build-base build-onboard-${arch} --install-base install-onboard-${arch} \
      --cmake-args -DDRONE_CITY_NAV_ENABLE_SIMULATION=OFF -DDRONE_CITY_NAV_ENABLE_CUDA_MPPI=${cuda_mppi}
    built colcon --log-base log/tools/board/colcon-${arch} build --packages-select flight_supervisor \
      --build-base build-onboard-${arch} --install-base install-onboard-${arch} \
      --cargo-args --release --jobs \${cargo_jobs}
    echo \"== build end \$(date -u +%H:%M:%S)\"
    # The supervisor's unit tests, in the environment colcon built it in and from outside the checkout (Makefile,
    # quality-rust); before the package's, two of which assume the development host's speed and fail under
    # emulation.
    (set +u; source build-onboard-${arch}/flight_supervisor/colcon_command_prefix_build.sh; set -u
     cd / && cargo test --manifest-path /workspace/flight_supervisor/Cargo.toml \
       --target-dir /workspace/build-onboard-${arch}/flight_supervisor --release --locked --jobs \${cargo_jobs} 2>&1)
    echo \"== supervisor tests end \$(date -u +%H:%M:%S)\"
    ctest --test-dir build-onboard-${arch}/drone_city_nav --output-on-failure 2>&1
    echo \"== tests end \$(date -u +%H:%M:%S)\"
  " 2>&1 | tee -a "${log}"
echo "== onboard image ${image} end $(date -u +%H:%M:%S)" | tee -a "${log}"
