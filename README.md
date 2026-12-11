# Franka Panda and FR3 teleoperation with Quest 3

Teleoperate one or two legacy Franka Panda (FER) arms or two Franka Research 3
(FR3) arms with the Quest 3 over USB. Use Ubuntu 22.04 and Docker Compose v2.
Hardware runs require a PREEMPT_RT host, compatible firmware, and a wired robot
network.

## 1. Build the ROS workspace

On the PC host, clone the repository if you need a checkout.

```bash
git clone https://github.com/jiachunl0727/franka_teleoperation.git
```

From the repository root, build and open the container for your robots. Both
images compile the ROS workspace during the Docker build. Rebuild the selected
image after code changes. Host YAML edits take effect on the next launch.

### Panda

```bash
docker compose -f docker/compose.yaml build
docker compose -f docker/compose.yaml run --rm panda-ros2
```

### Dual FR3

```bash
docker compose -f docker/fr3-compose.yaml build
docker compose -f docker/fr3-compose.yaml run --rm fr3-ros2
```

## 2. Select the runtime profile

- One Panda uses [single_panda.yaml](src/teleop_bringup/config/single_panda/single_panda.yaml).
- Two Pandas use [dual_panda.yaml](src/teleop_bringup/config/dual_panda/dual_panda.yaml).
- Two FR3 arms use [dual_fr3.yaml](src/teleop_bringup/config/dual_fr3/dual_fr3.yaml).
  It defaults to `mock`.

Both containers mount the repository at `/ws` and expose the host parameter
files through their installed ROS package shares.

Set `pipeline.backend` to `mock` for a robot-free run. Before setting it to
`hardware`, verify the selected robot IPs, controller mapping, home path, Hand
settings, and safety geometry for your setup. Put settings in the selected YAML
and restart bringup after edits. [Configuration reference](docs/LAUNCH_CONFIGURATION_INVENTORY.md)

## 3. Connect and start the Quest

In a second **host** terminal at the repository root, build the APK on first
setup and after Quest app changes.

```bash
docker compose -f docker/android-compose.yaml build android-build
docker compose -f docker/android-compose.yaml run --rm android-build gradle assembleDebug
```

Enable Developer Mode, connect the headset with a USB data cable, and accept
its USB debugging prompt. Start ADB and confirm the headset shows as `device`.

```bash
docker compose -f docker/android-compose.yaml up -d quest-adb-server
docker compose -f docker/android-compose.yaml run --rm quest-adb adb devices -l
bash scripts/quest_adb_reverse.sh 45454
```

Run `bash scripts/quest_install.sh` to install and launch a new APK. If it is
already installed, open **Franka Quest Teleop** on the headset.

<details>
<summary>Run while the headset is unworn</summary>

Run the first command to stream while the headset is unworn. Run the second when
you return to normal headset use.

```bash
docker compose -f docker/android-compose.yaml run --rm quest-adb \
  adb shell am broadcast -a com.oculus.vrpowermanager.prox_close
docker compose -f docker/android-compose.yaml run --rm quest-adb \
  adb shell am broadcast -a com.oculus.vrpowermanager.automation_disabled
```

</details>

## 4. Launch and operate

For hardware, stop any existing control session and activate FCI in Desk for
each selected robot. Keep the physical stop accessible. Release the triggers
and center the sticks. Leave each enabled Hand empty with room to calibrate.

In either ROS container, select the profile that matches the robot setup.

```bash
source /opt/teleop/install/setup.bash
profile=single_panda  # Choose single_panda, dual_panda, or dual_fr3.
ros2 launch teleop_bringup teleoperation.launch.py \
  runtime_config:="/ws/src/teleop_bringup/config/${profile}/${profile}.yaml"
```

The FR3 profile targets two FR3 Arm v2.0 robots running System Image 5.9.2.
Before selecting the hardware backend, verify Arbitrary Mounting for both
sideways-installed arms and follow the [FR3 commissioning notes](docs/DUAL_FR3.md).
Recenter the Quest while facing the shared world `−Z` direction.

Before engaging, check the headset shows USB connected and clock valid. For a
hardware run, wait for `Arm control ready` for each arm and
`Hand calibration ready` for each enabled Hand.

| Quest control | Action |
| --- | --- |
| Assigned index trigger | Release, then hold to engage. Release to hold the arm in place. |
| Right B or left Y while holding the trigger | Track orientation while holding position. |
| Right stick left / right | Close / open the right-assigned Hand. |
| Left stick right / left | Close / open the left-assigned Hand. |
| Center the stick | Stop unfinished Hand motion. |
| Right A or left X | With the trigger released and homing enabled, hold for one second, then release to start homing. |
| Left Menu | Press to start or stop a bag in menu recording mode. |

## 5. Stop or reconnect

- To finish a menu recording, press left Menu and wait for `Recording idle`
  in the launch terminal. Panda saves bags under `log/quest_bags/` and FR3
  under `log/fr3/quest_bags/`.
- Release the triggers and center the sticks. Press **Ctrl+C** in the ROS
  terminal to stop bringup. Use `exit` to leave the container.
- After a USB replug, rerun `bash scripts/quest_adb_reverse.sh 45454` on the
  host.
- After a CBF protective hold, keep the trigger released on each arm until
  all tracking statuses return to `position_hold`, then press to re-engage.
- After input loss or recentering, wait for valid input, then release and press
  the trigger to re-engage.

[Startup and recovery procedures](docs/TELEOPERATION_RUNTIME.md#startup-and-stop-diagnostics)
