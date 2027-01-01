# ROS 2 MPC controller contract

The ROS 2 controller accepts the embedded `wolf_planner` through its existing
`EXT` mode. Build the matching `wolf_wbid` and `wolf_controller_core` revisions:
the planned-contact API and named postural reference receiver are coordinated
changes. Starting the controller alone keeps the WPG workflow.

## Combined ROS 2 bringup

The robot entrypoint starts the controller and planner together by default.
After building the compiled application image through
[wolf-setup](https://github.com/graiola/wolf-setup), run it from that checkout:

```bash
./run_docker.sh --gui -- ros2 launch spot_description controller.launch.xml robot_name:=spot1
```

The image entrypoint loads the installed workspace and numerical environment.
The ROS commands elsewhere in this document run inside that application
container; `./run_docker.sh` opens an interactive shell. Source changes are
compiled during image construction, with native development checks performed
inside a prepared builder/development container.

`launch_planner` and `planner_autostart` default to `true`. Passing
`launch_planner:=false` selects controller-only bringup without resolving or
loading the planner package. The generic controller launch includes the shared
`wolf_description_utils/launch/planner.launch.py` adapter, which exports the
selected robot's physical model and includes the planner's ROS 2
`launch_planner.launch.py`. Both launches apply `robot_name` once, so the example
places the controller and planner in `/spot1`. An empty `robot_name` uses `/`.
`use_sim_time` reaches the planner and the controller bringup nodes. The robot
state publisher uses the relative `joint_states` topic within that namespace and
an empty TF prefix when the namespace is empty. The delayed controller spawner
declares its namespace and clock explicitly, preserving them after the enclosing
launch group has exited.

| Bringup argument | Planner setting |
| --- | --- |
| `planner_type` | `default` or `adaptive`; default is `default` |
| `planner_autostart` | `autostart`; paired bringup defaults to `true` |
| `planner_config_package` | Package owning the planner model/configuration |
| `planner_config_directory` | Configuration directory relative to that package |
| `planner_params_file` | Additional ROS 2 parameter YAML, applied last |
| `planner_urdf_file` | Override the generated model URDF |
| `planner_task_file` | Override `task.info` |
| `planner_reference_file` | Override `reference.info` |
| `planner_gait_file` | Override `gait.info` |

An empty `planner_urdf_file` exports the robot-owned xacro with the controller's
selected sensor payload. Physical links, inertias and joint limits are retained;
simulation/control extensions and the controller's floating root are excluded.
The launch removes its temporary export at shutdown. The twelve-joint MPC
contract admits leg-only models. Spot with `arm_name:=kinova` can explicitly
select `mpc_contract_profile:=spot_kinova_v1`. Its version 3 observation and
policy topics are under `wolf_controller/loco_manipulation/`. They carry a
28-state and 28-input policy, the model and ordered joint names, and the
current controller epoch. This profile requires the matching default or
adaptive planner and guarded `LOCO_MANIPULATION` admission.
Other empty file overrides use the selected configuration for `robot_model`.
The additional parameter YAML has the same precedence as the standalone planner
launch: values in that file override launch-provided parameters, including
`autostart` and `use_sim_time` if present. Controller parameters continue to use
the separate `controller_params` and `controller_params_file` arguments.

Paired startup enables the planner's guarded start sequence. It waits for
operator-driven ACTIVE controller state, compatible observations and a valid
reference stream; it never issues stand-up or motion commands. Set
`planner_autostart:=false` to retain manual mode entry. The managed planner
consumes only the controller-selected velocity with automatic trot/stance
selection and standalone pose goals disabled. The controller's existing startup
timers remain unchanged. The standalone planner launch keeps conservative
manual-admission defaults for independent inspection.

The keyboard executable is the installed `scripts/ros2/keyboard_node` Python
program using `rclpy`; `plot_node` is built from `src/ros2/plot_node.cpp` in an
ament build. ROS 2 launch, keyboard Python imports and launch-test dependencies
are declared in `package.xml`.

## Observation

`wolf_controller/mpc_observation` is a relative topic in the robot namespace,
with reliable depth-one QoS and `wolf_msgs/msg/MpcObservation` messages. The
controller exposes `mpc_contract_version: 2` and `mpc_world_frame: world` for
planner compatibility checks. Both describe the actual transport and reject
configuration overrides or runtime changes.

| Field | Layout |
| --- | --- |
| `state.value[0:6]` | Linear and angular centroidal momentum divided by robot mass, in world axes |
| `state.value[6:9]` | Floating-base world position |
| `state.value[9:12]` | Unwrapped yaw, pitch, roll (ZYX Euler angles) |
| `state.value[12:24]` | Twelve leg joint positions in `mpc_joint_names` order |
| `input.value[0:12]` | Four world contact forces (xyz), in `mpc_contact_names` order |
| `input.value[12:24]` | Twelve joint velocities in the same joint order |
| `mode` | Planner contact bits: LF=8, RF=4, LH=2, RH=1 |
| `time` | Accumulated controller update periods in seconds, including dropped publications |

Slice endpoints are exclusive. Both vectors contain exactly 24 values.
The first six state entries are normalized momentum, not base velocities.

`mpc_contact_names` defaults to feet with the `lf`, `lh`, `rf`, `rh` prefixes,
in that order. `mpc_joint_names` defaults to the SRDF leg joints in the same limb
order, using each joint's actual model index. Arm joints are excluded. Set both
parameters explicitly when your naming or planner model order differs. They
must match the planner's task configuration exactly; the observation message
does not carry joint names. These configuration parameters cannot be changed
while the controller is configured. An invalid mapping disables only MPC
observation publication and emits a warning; the normal controller remains
available.

`wolf_controller/contact_forces` uses the `world` frame for its positions,
measured forces and desired forces. Consumers must respect the message frame
or transform explicitly. In EXT, desired
contact flags describe the inverse-dynamics contact constraints.

## References and lifecycle

References remain under `wolf_controller/reference/` in the robot namespace:
`<foot>`, `<foot>_wrench`, `waist`, and `postural`. Cartesian and force references
use `world`. Postural messages contain explicit joint names and finite position
and velocity arrays; omitted arm joints keep their existing references.

The additional `contacts` topic uses `wolf_msgs/msg/ContactForces`. Fill `name`
with each of the robot's four foot names exactly once, and fill `des_contact`
with the corresponding planned stance flags. This is the contact mode at the
evaluated policy time, rather than the measured contact mode. Partial, duplicate,
and unknown names are rejected atomically. Other message fields are not used.
Publish the complete reference set, including contacts, before requesting MPC.

Use the existing `wolf_controller/set_control_mode` service
(`wolf_msgs/srv/String`, `data: MPC` to enter, `data: WPG` to leave). `MPC` is a
guarded service action that selects the existing EXT mode; state telemetry still
reports `EXT`. It requires ACTIVE state, a valid observation mapping, a fresh
contact command already adopted by the controller thread and fresh, validated
references on all ten WBID channels: four
foot Cartesian tasks, four point-force tasks, waist and postural. Postural
readiness requires every leg joint, while arm joints may be omitted. No CoM
reference is required by the EXT task stack. Missing first deliveries, stale
references and an invalid mode return `success: false`.

Each accepted reference must have arrived within
`mpc_contact_reference_timeout` seconds (default 0.25). Age uses steady receipt
time, so ROS clock changes cannot extend the deadline. Cartesian and wrench
messages need explicit `world` frames to count toward MPC readiness. Cartesian
pose and twist share a buffer, and reset generations prevent an in-flight old
callback from restoring readiness. A prepared MPC stream survives the WPG-to-EXT
task reset. Contact adoption also prevents interactive marker callbacks from
replacing MPC Cartesian references.

The separate DDS topics do not form an atomic policy snapshot. These guards
bound the age of each channel and validate its dimensions and values; they do
not prove that all channels came from the same solve or publisher. Planner
publication stamps can support diagnostics, but are not an atomicity guarantee.

While active EXT uses an adopted contact stream, expiry of contacts **or any
individual reference channel** calls the existing
`ControllerCore::emergencyStop()` on the controller thread and requests WPG.
The existing ANOMALY state zeros desired joint velocities and executes stand-down
impedance before returning to IDLE. This is the controller's existing emergency
response, not a hardware power-off. Fresh messages alone do not restart the
robot. A mere WPG request is insufficient because normal mode changes wait for
all feet to be in contact. If a requested EXT transition is still pending in WPG
when its prepared references expire, it is canceled before the core update.

Both `data: MPC` and `data: EXT` require these guards. The mode-toggle service
uses the same readiness checks. A successful response acknowledges a queued
request; observe `controller_state.current_mode: EXT` for adoption. Readiness is
checked again on the control thread, so a request can be canceled if references
expire between admission and application. Starting the controller alone never
selects MPC or EXT automatically.

Deactivation and reactivation invalidate every reference generation, including
callbacks already in flight. All streams must be refreshed before the next MPC
entry. The selected body Twist is forwarded from the controller's normal/priority
arbitration to `wolf_planner/twist`; zero is forwarded on expiry or non-ACTIVE
state. See [runtime ownership and service semantics](runtime_lifecycle.md).

## Validation

`test/mpc_contract_test.cpp` runs without ROS and checks the 24/24 layout,
individual contact bits, both trot diagonals, reordered names, invalid command
rejection, entry prerequisites, active timeout stops and cancellation of a
deferred EXT request. Build it directly with C++17, or enable
`BUILD_TESTING` in the package build.

`test/test_ros2_bringup.py` expands the actual XML launch and installed planner
Python launch with ROS 2 launch APIs. It resolves the installed Wolf keyboard,
plot and planner executables but starts no processes. Only the external
robot-description/world launch and xacro result are fixtures. A real
`LaunchService` executes deferred timer events with their delays set to zero in
the test, preserving the native group-scope behavior. Run it in the matching
built and sourced planner workspace:

```bash
colcon test --packages-select wolf_controller
colcon test-result --verbose
# Or run just the launch regression against the sourced install:
python3 -m pytest -q src/planner/wolf_controller/test/test_ros2_bringup.py
```

The native installed-plugin test and optional robot-model lifecycle suite are
documented in [runtime lifecycle validation](runtime_lifecycle.md). Those tests
exercise genuine ROS 2 publishers, services and loaned interfaces. Physics
simulation, closed-loop walking and physical robot acceptance remain separate
from the launch graph and model-interface checks.
