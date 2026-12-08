# Arm teleop with the SpaceMouse

`viam:spacemouse:jog` turns a 6-axis `input_controller` into fluid end-effector
motion via the motion service's teleop pipeline.

End-effector speed is bounded directly by `translation_mm_per_sec` and
`rotation_deg_per_sec` — the service maintains a virtual goal pose that
advances at that rate, independent of the arm's physical maximum.

Joint velocity is independently bounded via Jacobian scaling: each tick the
service computes the Jacobian at the arm's current configuration, projects
the TCP delta into joint space, and scales the TCP delta down if any joint
would exceed `max_joint_vel_degs_per_sec`. This prevents singularity whips
(near a singularity, tiny TCP motion requires huge joint motion). Damped
least-squares makes the behavior smooth right up to the singularity instead
of blowing up.

## Prerequisites

- An arm.
- A 6-axis `input_controller` (SpaceMouse, gamepad, etc.).
- A `rdk:service:motion/rdk:builtin:builtin` with these attributes:

```json
{ "teleop_smooth_alpha": 0.5, "teleop_interpolate_override": false }
```

## Config

```json
{
  "name": "jog",
  "api": "rdk:service:generic",
  "model": "viam:spacemouse:jog",
  "attributes": {
    "arm": "my-arm",
    "input_controller": "my-spacemouse",
    "translation_mm_per_sec": 150,
    "rotation_deg_per_sec": 30
  }
}
```

| field                     | default    | notes                                                                    |
|---------------------------|------------|--------------------------------------------------------------------------|
| `arm` *(required)*        | —          | Arm resource name.                                                       |
| `input_controller` *(req)*| —          | Input controller resource name.                                          |
| `motion`                  | `"motion"` | Name of the motion service.                                              |
| `gripper`                 | —          | Optional gripper resource name. Toggled by `gripper_button`.             |
| `gripper_button`          | `"ButtonMenu"` | Button Control that toggles the gripper on `ButtonPress`.            |
| `deadband`                | `0.05`     | Minimum axis magnitude to register.                                      |
| `translation_mm_per_sec`  | `150`      | TCP speed at full stick, in mm/s. Direct cap.                            |
| `rotation_deg_per_sec`    | `30`       | TCP rotation speed at full stick, in deg/s. Direct cap.                  |
| `max_joint_vel_degs_per_sec` | `90`    | Per-joint velocity cap enforced via Jacobian scaling. Prevents whipping near singularities. |
| `tick_hz`                 | `50`       | Drain loop rate.                                                         |
| `auto_start`              | `true`     | Engage on configure. When false, the arm is not driven until `start`.    |
| `streamed`                | `false`    | Drive the arm with one continuous streamed move per jog. See [Streamed mode](#streamed-mode). |
| `streamed_max_joint_vel_degs_per_sec` | `30` | Streamed mode only. Velocity cap for every joint, in deg/s.         |
| `streamed_max_joint_acc_degs_per_sec2` | `60` | Streamed mode only. Acceleration cap for every joint, in deg/s².   |
| `streamed_runway_ms`      | `100`      | Streamed mode only. How far ahead of the arm the service keeps it supplied with trajectory points, in ms. At least `20`. |
| `streamed_max_lag_ms`     | `200`      | Streamed mode only. How far behind the trajectory the arm may be before the service ends the move, in ms. |

## DoCommand

`start` and `stop` hand the arm to the SpaceMouse and take it back, so another
service can share the arm.

| command                   | effect                                                                   |
|---------------------------|--------------------------------------------------------------------------|
| `{"command": "start"}`    | Engage. The teleop pipeline opens on the next deflection.                |
| `{"command": "stop"}`     | Disengage; the gripper button is ignored until `start`. Parks the arm at its current pose and closes the pipeline; returns once no further goal will be sent. In streamed mode, brakes the arm to rest and returns once the arm has finished the streamed move. |
| `{"command": "status"}`   | No change.                                                               |

Each returns `{"running": bool, "velocities": {...}}`. Repeating `start` or
`stop` is a no-op. A command map with no `command` key returns
`{"velocities": {...}}`.

The engaged state lives only in the running service. Any reconfigure of the
jog service or of its dependencies rebuilds it, and it comes back in the state
`auto_start` sets. A service that shares the arm must configure
`auto_start: false` so a rebuild never hands the arm back to the SpaceMouse.

## Streamed mode

In the default mode the motion service's teleop pipeline moves the arm with one
`MoveThroughJointPositions` call for each goal. Some arm modules plan every
such call as a trajectory that starts and ends at rest. The arm then stops
between goals, and the jog stutters. The Universal Robots module
(`viam:universal-robots`) does this as of version 0.8.1. Set `streamed` to
`true` for such an arm.

In streamed mode the jog service drives the arm itself, with the arm API's
`MoveThroughJointPositionsStreamed`. One jog is one streamed move: it starts at
the first deflection and ends when the arm is at rest again. Every 10 ms the
service moves the pose of the arm's end by the commanded motion, solves that
pose for joint positions next to the current ones, and adds a trajectory point
that moves toward them within the joint caps. The service does not send
teleop commands to the motion service in this mode. It still depends on the
motion service, because it reads the arm's pose in the world frame from it.

### Prerequisites

- The arm module implements `MoveThroughJointPositionsStreamed`, and
  viam-server serves it. RDK v1.18.0 does.
- If the arm is a Universal Robots arm, its config sets
  `reject_move_request_threshold_deg`, because the module refuses streamed
  moves without it. The module also rejects a trajectory point whose joint
  velocity or acceleration is over the arm's `speed_degs_per_sec` or
  `acceleration_degs_per_sec2`, so set those at or above
  `streamed_max_joint_vel_degs_per_sec` and
  `streamed_max_joint_acc_degs_per_sec2`.
- The arm runs at full speed. On a Universal Robots arm, the speed slider is at
  100%. An arm that runs slower than the trajectory's clock falls behind, and
  the service then ends the move, as described under
  [When a move fails](#when-a-move-fails).

Example for a Universal Robots arm:

```json
{
  "name": "jog",
  "api": "rdk:service:generic",
  "model": "viam:spacemouse:jog",
  "attributes": {
    "arm": "my-arm",
    "input_controller": "my-spacemouse",
    "streamed": true,
    "translation_mm_per_sec": 100,
    "rotation_deg_per_sec": 20,
    "streamed_max_joint_vel_degs_per_sec": 30,
    "streamed_max_joint_acc_degs_per_sec2": 60
  }
}
```

### Speed and caps

`translation_mm_per_sec` and `rotation_deg_per_sec` are the speeds of the arm's
end at full deflection. In streamed mode each applies to the combined
deflection, so pushing two translation axes at once does not exceed
`translation_mm_per_sec`.

The two joint caps apply to every joint. When the commanded motion needs a
joint to move faster than `streamed_max_joint_vel_degs_per_sec`, all joints
slow by the same factor, so the arm's end stays on the commanded line and moves
slower than commanded. The arm speeds up and brakes at no more than
`streamed_max_joint_acc_degs_per_sec2`. With the defaults, a joint at the
velocity cap takes 0.5 s to stop. While the arm brakes it holds the proportion
between its joints, not the line, so from a fast jog the arm's end can leave
the line by a few millimeters.

`max_joint_vel_degs_per_sec` is not used in streamed mode. `tick_hz` sets only
how often the service checks for a deflection that starts a move.

The arm executes points as it receives them, and it faults if it runs out of
points while the move is open. The service therefore keeps the arm supplied
`streamed_runway_ms` ahead. The arm answers a change of the input after about
that time. Raise the value if moves fail because the arm ran out of points.

### When the arm stops

The arm brakes to rest, and the service closes the streamed move, when:

- the user releases the input;
- the input controller reports a disconnect;
- the service receives the `stop` command, which returns once the arm has
  finished the move;
- the service closes or is reconfigured.

When the commanded motion has no solution, the arm brakes to rest and stays
there for as long as the deflection lasts, and the service logs a warning. That
happens at the edge of the arm's reach, at a joint limit, and where the
solution would jump to another configuration of the arm. A deflection in
another direction moves the arm again. Next to a singularity the arm moves in
the commanded direction but slower than commanded.

### When a move fails

The service ends the move and calls `Stop` on the arm when:

- the arm reports an error, for example because it rejected a trajectory point
  or ran out of points;
- a joint is further from the trajectory than the distance it covers in
  `streamed_max_lag_ms` at the velocity cap (6 degrees with the defaults, and
  never less than 2 degrees), which means that the arm is not running at full
  speed. The service compares the arm's joint positions with the trajectory
  ten times a second. Without this check, an arm that runs slower than the
  trajectory's clock would queue points and keep moving after the user
  releases the input.

The service logs the error and starts no new move for one second.

## Speed guide

| use case              | `translation_mm_per_sec` | `rotation_deg_per_sec` |
|-----------------------|--------------------------|------------------------|
| careful alignment     | `25`–`75`                | `10`–`20`              |
| general teleop        | `150`                    | `30`                   |
| rapid repositioning   | `250`–`400`              | `60`                   |

Both knobs are hard caps on the virtual goal's advance rate — the actual arm
tracks the goal, so TCP speed matches what you configure (bounded by the
arm's own physical capability if you set the knob higher than the arm can
move).

## Motion service attributes

The motion-service attributes shown above are the smoothness/interpolation
knobs the teleop pipeline consumes. The defaults in a stock motion service
(`teleop_smooth_alpha: 0.5`, no interpolation override) already match what
this module expects — override them only if you want to deviate.
