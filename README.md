# FR3 Pick and Place

ROS 2 Jazzy package that plans and executes a Franka Research 3 pick-and-place
sequence with MoveIt 2.

## Build

From the workspace root (`~/UA/MyoFranka`), deactivate Conda first if it is
active, then build:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select franka_fr3_moveit_config \
  fr3_pick_and_place --symlink-install
source install/setup.bash
```

If Conda is active, run this before sourcing ROS:

```bash
source "$(conda info --base)/etc/profile.d/conda.sh"
conda deactivate
```

## Run the simulation

The fake-hardware simulation mirrors commanded joint positions to `/joint_states`
so the robot moves in RViz. It is kinematic playback: it does not simulate
physical dynamics or validate a real grasp. The complete cycle was tested
successfully with the current waypoints.

In **Terminal 1**, start the stack:

```bash
cd ~/UA/MyoFranka
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch fr3_pick_and_place simulation.launch.py use_rviz:=false run_sequence:=true
```

In **Terminal 2**, request one cycle:

```bash
cd ~/UA/MyoFranka
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 service call /pick_and_place/start_cycle std_srvs/srv/Trigger "{}"
```

Wait for `success: true` before stopping the launch. Use `use_rviz:=true` to
open RViz. To inspect motion without RViz, run `ros2 topic echo /joint_states`.
If RViz fails to start inside the VS Code Snap, use a regular Ubuntu terminal.

The simulation places a 4 cm cube using
[simulation.yaml](config/simulation.yaml). Waypoints and gripper settings are in
[pick_and_place.yaml](config/pick_and_place.yaml); joint positions are radians
ordered by `joint_names`. The sequence is `home` → `approach_pick` → `pick` →
`approach_pick` → `approach_place` → `place` → `approach_place` → `home`.
The simulated gripper attaches the cube in MoveIt's planning scene but does not
verify contact or grasp force. Start a fresh simulation before another cycle so
the cube is reset to its configured pick pose.

## Hardware and EMG

The simulation launch uses fake hardware and must never be used to control a
physical robot. The hardware sequence is not validated for physical execution.
Before hardware use, validate the robot, waypoints, collision scene, gripper,
and ROS/Franka versions; follow the site's approved operating and stop
procedures. For setup instructions, see
[GUIA_PUESTA_EN_MARCHA_ROBOT.md](GUIA_PUESTA_EN_MARCHA_ROBOT.md).

The EMG integration uses a sustained cocontraction to request a cycle through
`/myofranka/orden`; it requires explicit operator arming. Loss of EMG does not
stop a cycle already in progress. See [myofranka_control.launch.py](launch/myofranka_control.launch.py)
and the launch parameters before use. To connect a separate EMG acquisition PC
to the fake-hardware simulation over ROS 2/DDS, follow
[GUIA_EMG_RED_SIMULACION.md](GUIA_EMG_RED_SIMULACION.md).
