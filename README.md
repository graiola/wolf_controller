# wolf_controller

ROS 2 `ros2_control` plugin for WoLF quadrupeds. The supported workspace targets
ROS 2 Jazzy. WPG locomotion remains available without the optional
`wolf_planner`; MPC uses the same joint/IMU interfaces, whole-body solver and
robot command authority.

## Build and launch

Use [wolf-setup](https://github.com/graiola/wolf-setup) to install the coordinated
workspace, then build with ament/colcon:

```bash
colcon build --packages-up-to wolf_controller
source install/setup.bash
ros2 launch wolf_controller wolf_controller_bringup.launch.xml \
  robot_model:=spot robot_name:=spot1
```

The plugin exports `wolf_controller/WolfController` as a
`controller_interface::ControllerInterface`. ROS 1 sources, build branches and
plugin exports, and the RT GUI/logger integrations have been removed. RViz and
PlotJuggler remain optional ROS 2 visualization tools. The separate `plot_node`
executable links RViz visual tools; the controller plugin and its public CMake
exports do not require RViz, Qt or Ogre.

The [MPC transport contract](docs/mpc_ros2_contract.md) documents observation
layout, reference readiness, frame conventions and planner bringup. The
[runtime lifecycle contract](docs/runtime_lifecycle.md) documents initialization,
teardown, command arbitration and the native validation commands. Vision60
bringup is owned by its robot-description package and Tactix's Nav2 provider.
