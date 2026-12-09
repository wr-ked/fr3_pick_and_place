# FR3 Pick and Place

ROS 2 package for a four-waypoint Franka Research 3 pick-and-place sequence. MoveIt 2
plans each joint-space move and the Franka gripper actions control opening and grasping.

For the step-by-step procedure to transfer this package by USB and check it on a real
robot, see [`GUIA_PUESTA_EN_MARCHA_ROBOT.md`](GUIA_PUESTA_EN_MARCHA_ROBOT.md). The
hardware sequence is not validated for physical execution.

The workspace was built and partially smoke-tested with ROS 2 Jazzy. ROS 2 Humble
compatibility has not been verified; the Humble build and Franka/MoveIt package
versions must be checked before using it on a Humble system.

## Waypoints

The sequence first moves the robot to its configured home posture, then:

1. Move to `approach_pick` and open the gripper.
2. Move to `pick` and close the gripper around the object.
3. Keep the gripper closed while moving through `approach_place` to `place`.
4. Open the gripper at `place`.
5. Move back through `approach_place`, then return to `home` and close the gripper.

Home is the FR3 start posture used by the workspace's `move_to_start_example_controller`.
It can be adjusted with the `home` parameter. Each pick-and-place waypoint is an array of
seven joint positions in radians, in the order listed by
`joint_names` in [`config/pick_and_place.yaml`](config/pick_and_place.yaml). The approach
points should be chosen to keep the arm and carried object clear of the work surface.
MoveIt plans each segment independently; this does not guarantee a straight Cartesian
path between waypoints.

The four supplied joint configurations are stored in the parameter file in radians,
converted from the angles provided in degrees. Update the gripper settings for the
object before enabling the cycle service:

```yaml
    waypoints:
      approach_pick: [j1, j2, j3, j4, j5, j6, j7]
      pick: [j1, j2, j3, j4, j5, j6, j7]
      approach_place: [j1, j2, j3, j4, j5, j6, j7]
      place: [j1, j2, j3, j4, j5, j6, j7]
    gripper:
      open_width: 0.08
      grasp_width: 0.03
      speed: 0.05
      force: 10.0
```

Replace the example gripper values with measured and validated values; the node rejects
invalid gripper settings. The cycle service is disabled by default. When enabled, the node
waits on `/pick_and_place/start_cycle`; it does not move until a request is received.
The launch supplies the FR3 URDF, SRDF, and kinematics configuration used by
MoveIt; if launching the server separately, keep its `robot_ip`, gripper, and
fake-hardware arguments consistent with the MoveIt launch.

## MyoFranka EMG integration

The integrated flow uses `MyoFranka_1_Estados.m` to detect the existing sustained
cocontraction gesture and publish one `INICIAR_CICLO` message on
`/myofranka/orden`. Individual biceps/triceps gestures no longer command individual
robot or gripper movements.

The package's `myofranka_receptor_fr3.py` gates the request using fresh EMG, stable
rest before arming, state 3 at the start request, explicit operator arming through
`/myofranka/armar`, and the
`permitir_movimiento`, `mapa_verificado`, and `habilitar_pinza` parameters. On an
accepted gesture, it calls the C++ sequence service. A completed cycle disarms the
gate; an operator must arm again before the next cycle. `mapa_verificado` is an
operator assertion, not an automatic collision-scene inspection.

Start the real-robot stack only after the hardware, poses, gripper, collision scene,
and ROS/Franka versions have been validated:

```bash
ros2 launch fr3_pick_and_place myofranka_control.launch.py \
  robot_ip:=ROBOT_IP \
  cycle_enabled:=true \
  permitir_movimiento:=true \
  mapa_verificado:=true \
  habilitar_pinza:=true
```

The launch starts MoveIt, the persistent cycle service, and the EMG gate. It does
not arm the gate or start a cycle. Verify the system and explicitly arm only under
the site's approved procedure:

```bash
ros2 service call /myofranka/armar std_srvs/srv/Trigger "{}"
```

Then run `MyoFranka_3_Completo.m` with `soloPruebas = false` only after confirming
that MATLAB and ROS 2 use the same network/domain and the test topic path has been
validated. A sustained cocontraction submits one cycle request. The node disarms on
completion, so re-arm manually for another cycle.

The EMG gate only guards the start request. Loss of EMG does **not** interrupt a
cycle already executing; use the site's physical stop procedure if needed. ROS
goal cancellation is not an emergency stop. The pick-and-place sequence has not
been validated on a physical FR3, and these defaults are not authorization to
execute it.

## Build and run

This command documents the Jazzy build environment used for validation. For the
site's Humble computer, follow [`GUIA_PUESTA_EN_MARCHA_ROBOT.md`](GUIA_PUESTA_EN_MARCHA_ROBOT.md)
instead; Humble compatibility has not yet been verified.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select franka_gazebo_bringup franka_fr3_moveit_config \
  fr3_pick_and_place --symlink-install
source install/setup.bash
```

## Gazebo simulation

The simulation launch starts Gazebo FR3, its arm and finger trajectory controllers,
MoveIt, a configurable 4 cm / 50 g cube, and simulated Franka gripper action servers.
The cube is also added to MoveIt's collision scene. The sequence is **not** run by
default:

```bash
ros2 launch fr3_pick_and_place simulation.launch.py
```

On a headless machine, run Gazebo without its GUI:

```bash
ros2 launch fr3_pick_and_place simulation.launch.py \
  use_rviz:=false gz_args:="-s -r empty.sdf"
```

Edit [`config/simulation.yaml`](config/simulation.yaml) to set the cube pose and size,
and [`config/pick_and_place.yaml`](config/pick_and_place.yaml) to adjust the four joint
targets and home. Set the cube pose to match the gripper pose at `pick`, and verify all
targets in RViz/Gazebo before enabling the cycle service:

```bash
ros2 launch fr3_pick_and_place simulation.launch.py run_sequence:=true
ros2 service call /pick_and_place/start_cycle std_srvs/srv/Trigger "{}"
```

In Gazebo, a successful simulated `Grasp` command uses Gazebo's detachable-joint plugin
to latch the cube to the hand, and MoveIt's scene is updated to track it. This is a
kinematic latch: it does **not** verify finger contact, grasp force, or whether the
object is actually between the fingers. The simulation tests trajectory execution and
pick/place flow, not physical grasp reliability. The default gripper width/force are
provisional values for the test cube.

The simulation launch requires the workspace's Gazebo, Franka, MoveIt, and ROS-Gazebo
packages. `run_sequence:=true` enables only the cycle service; robot motion begins
only after a service request. Before enabling execution on hardware, validate the waypoints,
collision scene, object, gripper settings, and sequence; keep protective and emergency
stops available during hardware testing.
