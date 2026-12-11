# Container workflow

Build and enter the Panda or dual FR3 container using the commands in the
[main README](../README.md#1-build-the-ros-workspace). Both images build the ROS
workspace during the Docker build. Panda links against its patched legacy
libfranka and FR3 links against its own patched version. Rebuild the selected
image after source changes.

Inside either container, source `/opt/teleop/install/setup.bash`. Both containers
mount the host repository at `/ws`, so `runtime_config` can point directly to
a YAML under `/ws/src/teleop_bringup/config`. ROS package lookups use installed
`share/<package>` directories under `/opt/teleop/install`. Compose mounts the
host parameter directories there as well, so edits to files resolved through
`package://` take effect when the launch restarts.

For a separate manual Panda development build with tests enabled, use the
[development workflow](../docs/DEVELOPMENT.md). That build writes to the
host-mounted `/ws/build` and `/ws/install`.

For extra packages in a running development container, run `apt-get update`
before installing them. The image removes APT package indexes to reduce
its size, and `rosdep update` refreshes only ROS dependency mappings.

ROS builds use `--base-paths src` to restrict discovery to ROS sources.
`android/COLCON_IGNORE` also excludes the Android project from default colcon
discovery. Build the APK with the separate Gradle/NDK container below.

Docker shares the host kernel. Physical FCI control uses the host's PREEMPT_RT
kernel and the Compose real-time and memory-lock settings. Use a native Linux
Docker host for FCI.

## Quest Android build and ADB

The native C++ OpenXR toolchain and USB ADB service are defined separately. Debug signing credentials persist in the `android-signing` Docker volume so APK updates keep the same signature:

    docker compose -f docker/android-compose.yaml build
    docker compose -f docker/android-compose.yaml run --rm android-build gradle assembleDebug

For USB deployment, authorize the Quest over a physical cable, then:

    docker compose -f docker/android-compose.yaml up -d quest-adb-server
    docker compose -f docker/android-compose.yaml run --rm quest-adb adb devices

The ADB server container has direct `/dev/bus/usb` access and is not exposed on a host port. Never use wireless ADB. USB permissions and device hotplug are host-dependent. See `docs/DEVELOPMENT.md` for details.

## Optional MATLAB reports

`matlab-compose.yaml` is separate from the ROS and Android environments. It uses
the official R2024b image, mounts `analysis/matlab` read-only and `log` read/write,
and binds its browser port to localhost. An eligible MATLAB license is required;
Docker does not include or transfer a license. See
[first-time setup, batch licensing and handover](../docs/TRAJECTORY_MONITORING.md#first-time-matlab-docker-setup-and-licensing).
Teleoperation and CSV export work without starting this container.
