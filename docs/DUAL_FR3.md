# Dual Franka Research 3 teleoperation

This profile uses FR3 Arm v2.0, System Image 5.9.2, and the stock Franka Hands.
The Panda Compose service remains available using its existing commands.

From the repository root, build and run the FR3 service.

```bash
docker compose -f docker/fr3-compose.yaml build
docker compose -f docker/fr3-compose.yaml run --rm fr3-ros2
```

Inside the container, start the robot-free profile.

```bash
source /opt/teleop/install/setup.bash
ros2 launch teleop_bringup teleoperation.launch.py \
  runtime_config:=/ws/src/teleop_bringup/config/dual_fr3/dual_fr3.yaml
```

The launch argument points to the source YAML in the repository mounted at
`/ws`. The ROS workspace is built into the image at `/opt/teleop/install`.
Compose also mounts the package config directories under the installed ROS package
shares so `package://` references resolve to the current host YAML.
Edit the host YAML and restart launch. Use the existing Quest USB and ADB
workflow. Bags go to `log/fr3/quest_bags` on the host.

| Item | Left | Right |
| --- | --- | --- |
| Robot IP | 192.168.3.102 | 192.168.3.101 |
| Base origin in world (m) | (0, 0, 0) | (0.470, 0, 0) |
| Base rotation in world | Identity | 180° about Z |
| Stationary gravity in base axes | +Y | −Y |
| Quest reference quaternion (xyzw) | [0, 0, 1, 0] | [0, 0, 0, 1] |

Room up is world −Y. Recenter the headset while facing world −Z. The table
is the infinite plane at world Y = +0.500 m. Its inward CBF normal is
`[0, -1, 0]`, so the signed `height_m` offset along that normal is `-0.500`.

The dynamics XML is derived from [Franka's pinned FR3 v2 description](https://github.com/frankarobotics/franka_description/tree/7aeeddc449edf8d62b594f9e36a81da53e7796f9/robots/fr3v2)
with the stock Hand and each finger fixed at 20 mm travel for inertial
calculation. The CBF geometry uses containing capsules fitted to the upstream arm and Hand
collision meshes, plus capsule covers of the stock finger mount and tip boxes, moved using measured finger
opening. Home targets begin side by side and must be checked along the
approach as well as at the target.

Hardware commissioning requires both Control units to have Arbitrary Mounting
configured for their physical orientations. At startup, a stationary FCI
gravity report of `[0, 0, -9.81]`
produces a warning for the sideways mount. The teleop dynamics model keeps
using the configured mounting vectors. Non-finite reports and other gravity
mismatches stop startup. Check actual Hand grasp settings and clearance, paired
startup, stop behavior, and callback timing before filtered dual-arm operation.
The firmware supplies gravity compensation.

## Collision viewer

Open the [shared collision viewer](figures/collision_model/viewer.html) and select
**FR3 v2**. Gray shows the pinned upstream collision STL meshes for links 0–7
and the stock Hand housing, plus the stock finger boxes from the upstream
URDF. Green shows the configured CBF capsules. Enable the table cover to show
the volumes checked against the world Y plane in blue. The arm and opening
selectors use the individual base transforms and show the nominal opening.

To refresh the FR3 tab, expand the pinned description's
`robots/fr3v2/fr3v2.urdf.xacro` with `hand:=true` using Xacro in an environment
where `franka_description` is discoverable. Then run:

```bash
python3 scripts/visualize_umi_model.py --fr3-description /path/to/franka_description \
  --fr3-urdf /path/to/expanded-fr3v2.urdf
```

Running the generator without those options refreshes Panda using the FR3
data already embedded in the checked-in viewer.
