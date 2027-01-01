# ROS 2 controller lifecycle and command authority

## Ownership and timing

The supported deployment owns **one WoLF core per process**. The core has
process-wide configuration and robot-name storage. Construction rejects a
second concurrent core before it can modify those values or the shared local
parameter context. Cleanup releases the lease only after runtime destruction;
the same process can then configure a new core.

Separate controller managers inside the same Gazebo server do not isolate this
storage. Multiple WoLF robots require separate operating-system processes,
including separate Gazebo server processes. Namespaces alone do not isolate
cores.

`configure` parses the robot model, constructs the core, allocates WBID tasks and
solvers, loads task parameters, and creates ROS endpoints. URDF and SRDF can be
provided directly as `robot_description` and `robot_description_semantic` on the
controller node. The description publisher parameter services remain supported
when those strings are empty. No model or task initialization runs on the first
periodic update.

Before configuration, interface queries return an empty configuration. Activation
requires all actuated joint position, velocity and effort states, effort commands,
and ten IMU states (quaternion, angular velocity and linear acceleration). A
partial interface set never becomes an active controller. `use_contact_sensors`
is rejected because this plugin does not implement external contact-state
interfaces; the state estimator computes contacts.
When bringup spawns the robot, the state publisher's robot-description topic
includes the same simulator hardware interfaces as the spawn description.
An external consumer can select geometry-only output with
`robot_description_gazebo:=false`.

Each successful activation enters `IDLE` with zero efforts, discards buffered
velocity commands, and invalidates the MPC reference generation. It requires an
explicit stand-up command. The controller explicitly activates its managed ROS
publishers; the `ros2_control` lifecycle callback does not perform that step on
its behalf.

The update uses the supplied `period`, not the configured nominal period. The
nominal `period` defaults to 0.001 s and initializes filters/solvers. A zero
period (two cycles on the same simulation time) still checks the sensors, then
holds the last efforts without advancing the controller. While `IDLE` the efforts
are zero, so zero periods and intervals above `max_update_period` only skip the
cycle: a simulator can pause or jump its clock while it loads. In every other
state, consecutive zero periods that span more than `max_update_period` at the
nominal rate (a stalled clock) and an interval above `max_update_period`
(default 0.1 s) are errors. In every state, a negative period, backwards
controller time, nonfinite joint state, invalid IMU quaternion or nonfinite effort
returns a control error and zeroes hardware effort. Quaternion samples are
normalized after validation.

Deactivation, cleanup, error and shutdown stop and join the odometry worker and
zero effort commands. They invalidate buffered references and clear borrowed
interface handles. Reconfiguration can then rebuild the model. Destruction is
safe even when initialization/configuration never completed. Odometry copies a
fixed-size snapshot from the control thread with `try_lock`; the worker never
reads a model while it is being updated. Its wait uses a condition variable and
steady wall time, so a paused simulation clock cannot prevent teardown.

ROS device callbacks only fill a shared inbox. Service callbacks submit bounded
commands; the update thread owns core mutations. Lifecycle generations prevent
an admitted command from a previous activation from running after reactivation.
The wrapper drains callbacks before releasing their owner; a callback already
taken by an executor cannot access freed controller storage. Each WBID task
stops its executor before destroying its concrete callback state.

## Velocity selection

Inputs are relative to the robot namespace:

| Priority | Topic | Type |
| --- | --- | --- |
| High | `wolf_controller/priority_twist` | `geometry_msgs/msg/Twist` |
| Medium | `wolf_controller/joy` or `wolf_controller/keyboard` | Selected local device |
| Low | `wolf_controller/twist` | `geometry_msgs/msg/Twist` |

Every source expires independently after 0.5 s, including sources currently
preempted by a higher priority. Receipt age uses a steady clock as well as the
control-cycle lease, so pausing the simulation does not preserve old commands.
A zero high-priority Twist is a valid stop lease. Once that lease expires, a
lower-priority source may resume only if its own command is still fresh.
Nonfinite twists and malformed joystick messages produce a zero command;
undersized joystick arrays are rejected before indexing them.

The selected body-frame Twist is published on `wolf_planner/twist` by default
(configurable with `planner_twist_topic`; empty disables this output). It is
explicitly zero whenever the robot is not `ACTIVE`, after input expiry, on an
update error and during deactivation. Tactix/Nav2 continue to publish through
the existing normal/priority controller inputs and their collision-monitor
outputs. The planner consumes the selected command, preserving a single command
authority for WPG and MPC. Managed Vision60 planner configuration additionally
selects its walking gait from this velocity command.

Linear and angular limits accept a scalar fallback and per-axis values. Explicit
`default_base_linear_velocity_[x,y,z]` and
`default_base_angular_velocity_[roll,pitch,yaw]` take precedence over their scalar
fallbacks. Limits must be finite and nonnegative. They are loaded during
configuration.

## Service results

`stand_up`, `stand_down` and `reset_base` return success only after the control
thread has processed the request and telemetry reaches the requested target.
They use a reentrant service callback group, serialize conflicting transitions,
and wait outside the control thread. `service_completion_timeout` defaults to
60 s and must be finite and positive. A timed-out transition requests an
emergency stop and cannot replay when updates resume. A lifecycle change or
controller anomaly interrupts the wait with failure. This preserves Tactix's
90 s bounded Trigger-service completion contract.

Requests made while ANOMALY is published are rejected before queue admission,
so a rejected posture request cannot replay after the fault clears. Each fault
update resets posture to DOWN before exposing IDLE. A fresh stand-up admitted
after that visible IDLE transition survives the pending fault-exit callback;
callers do not need an extra settling cycle before submitting it.

Other setters and `set_control_mode` report **admission**, with application on the
next update. Callers must observe `controller_state.current_mode` to confirm
adoption. `MPC` and `EXT` are equivalent guarded requests: both require current
ACTIVE-state readiness and all eleven reference topics (contacts plus ten WBID
channels). The mode is rechecked on application, including requests named EXT.
Arm-equipped models keep WPG and disable the legacy MPC observation and
reference adoption path.
Emergency stop bypasses a full command queue and is processed before all queued
commands on the next cycle. It uses the existing ANOMALY/stand-down response;
it is not a hardware power disconnect.

A multithreaded executor permits emergency-stop service execution while a posture
service awaits completion. The control loop itself never waits for a ROS service
response or a posture callback.

Arm gain parameters are declared from the configured model. Impedance gains
are under `gains.Kp_arm.jN` and `gains.Kd_arm.jN` in model order, starting at
zero. Cartesian gains are under `gains.<end_effector>`. See the WBID package
for the stamped arm reference and hold behavior.

## Native validation

Run these source-build checks inside a prepared builder/development container.
Normal deployment uses the compiled `wolf-app:jazzy` image from
[wolf-setup](https://github.com/graiola/wolf-setup); the runtime image has no
source workspace or colcon build tree.

The package registers pure MPC contract, installed-plugin lifecycle and launch
regressions with CTest. The plugin test loads the installed plugin through
`pluginlib`, so a missing export or library dependency fails the test. Optional
robot fixtures add actual model-backed configure/activate/deactivate/reconfigure,
missing-interface, invalid-state, clock, service-deadline and DDS-publication
checks using real `hardware_interface` loaned interfaces:

```bash
colcon build --packages-up-to wolf_controller --cmake-args \
  -DBUILD_TESTING=ON \
  -DWOLF_CONTROLLER_TEST_URDF=/absolute/path/robot.urdf \
  -DWOLF_CONTROLLER_TEST_SRDF=/absolute/path/robot.srdf
source install/setup.bash
colcon test --packages-select wolf_controller_utils wolf_wbid wolf_controller_core wolf_controller
colcon test-result --verbose
```

The URDF must contain the controller's six floating-base coordinates and twelve
leg joints; the SRDF supplies the matching limb groups and `standdown` posture.
The fixture supplies measured joint/IMU samples through real loaned interfaces.
It does not simulate rigid-body dynamics or establish physical-robot readiness.
The command-routing fixture explicitly places the core in ACTIVE to test the
production input handlers and selected-Twist publisher. It proves normal and
priority commands, a zero stop lease, timeout, invalid input, and fresh-command
rearming; it does not prove a physical stand-up transition or walking stability.
Its fault-rearm regression also uses the real DDS services and wrapper queue
while advancing the actual state machine one tick at a time: rejected fault
requests must not replay, and fresh IDLE requests must reach INIT without being
erased by the deferred fault exit.
The optional planner launch tests skip when `wolf_planner` is absent, keeping
controller-only builds independent of the MPC numerical dependency closure.
Run them again in the complete planner workspace.
