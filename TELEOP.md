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
| `gripper`                 | —          | Optional gripper resource name. Toggled by `gripper_button`. Rotations pivot at its frame. See [Frames](#frames). |
| `operator_position`       | `"behind"` | Where the operator stands: `"behind"` the arm or in `"front"` of it. Sets the directions of the cap's pushes and tilts. See [Frames](#frames). |
| `gripper_button`          | `"ButtonMenu"` | Button Control that toggles the gripper on `ButtonPress`.            |
| `deadband`                | `0.05`     | Minimum axis magnitude to register.                                      |
| `translation_mm_per_sec`  | `150`      | TCP speed at full stick, in mm/s. Direct cap.                            |
| `rotation_deg_per_sec`    | `30`       | TCP rotation speed at full stick, in deg/s. Direct cap.                  |
| `max_joint_vel_degs_per_sec` | `90`    | Per-joint velocity cap enforced via Jacobian scaling. Prevents whipping near singularities. |
| `tick_hz`                 | `50`       | Drain loop rate.                                                         |
| `auto_start`              | `true`; `false` in streamed mode | Engage on configure. When false, the arm is not driven until `start`. |
| `streamed`                | `false`    | Drive the arm with one continuous streamed move per jog. See [Streamed mode](#streamed-mode). |
| `streamed_max_joint_vel_degs_per_sec` | `30` | Streamed mode only. Velocity cap for every joint, in deg/s. Keep it below the arm's own `speed_degs_per_sec`. |
| `streamed_max_joint_acc_degs_per_sec2` | `60` | Streamed mode only. Acceleration cap for every joint, in deg/s². Keep it below the arm's own `acceleration_degs_per_sec2`: a UR arm rejects a stream that exceeds its limits, and the service's `last_error` then names both settings. |
| `streamed_runway_ms`      | `100`      | Streamed mode only. How far ahead of the arm the service keeps it supplied with trajectory points, in ms. At least `20`. |
| `streamed_max_lag_ms`     | `200`      | Streamed mode only. How far behind the trajectory's clock the arm may be before the service ends the move, in ms, not counting the time the arm took to start. |
| `streamed_start_allowance_ms` | `500`  | Streamed mode only. How long the arm may take to start on a move without that time counting toward `streamed_max_lag_ms`, in ms. |
| `streamed_collision_check` | `true`    | Streamed mode only. Refuse motion that would bring the arm, or anything mounted on it, too close to another geometry. See [Collision check](#collision-check). |
| `streamed_collision_margin_mm` | `10`  | Streamed mode only. The closest that the collision check lets two geometries come, in mm. |
| `streamed_allow_empty_world` | `false` | Streamed mode only. Let a move start when the frame system has no geometry beside the arm's. The collision check then checks only the arm against itself. |
| `input_timeout_ms`        | `300`      | Streamed mode only. The service treats the input as released when no axis event has arrived for this long, in ms. `0` turns the timeout off. See [When the arm stops](#when-the-arm-stops). |

## Frames

The arm faces its base frame's +x. The operator stands either behind the arm,
looking the way it faces, or in front of it, facing it across its work area,
and `operator_position` says which. Forward on the cap is away from the
operator, and right is the operator's right:

| `operator_position` | cap forward | cap right | cap up |
|---------------------|-------------|-----------|--------|
| `"behind"`          | base +x     | base −y   | base +z |
| `"front"`           | base −x     | base +y   | base +z |

Pushing the cap moves the tool along these directions. Tilting the cap turns
the tool the way the cap turns, about the same horizontal directions: a
forward tilt swings the top of the tool forward, and a right tilt swings it to
the right. Twisting the cap turns the tool about its own axis, the way the cap
turns: a clockwise twist, seen from above, turns a tool that points down
clockwise. In streamed mode, tilts and a twist together turn the tool no faster
than `rotation_deg_per_sec`.

Every rotation pivots at the gripper's frame when `gripper` is set, so the
point that the gripper's frame marks, such as the tips of the jaws, stays where
it is and the arm's end swings around it. The service reads the gripper's
frame from the frame system when each jog starts. With no `gripper`, or when
the gripper has no frame, rotations pivot at the arm's end, and the service
logs a warning for a gripper whose frame it cannot read.

The directions are in the arm's base frame, which is the world frame when the
arm's frame in the machine's config has no rotation.

## DoCommand

`start` and `stop` hand the arm to the SpaceMouse and take it back, so another
service can share the arm. In streamed mode, `start` moves nothing while an axis
is deflected: the arm moves only after every axis has been inside the deadband.

| command                   | effect                                                                   |
|---------------------------|--------------------------------------------------------------------------|
| `{"command": "start"}`    | Engage. The teleop pipeline opens on the next deflection.                |
| `{"command": "stop"}`     | Disengage; the gripper button is ignored until `start`. Parks the arm at its current pose and closes the pipeline; returns once no further goal will be sent. In streamed mode, brakes the arm to rest and returns once the arm has finished the streamed move. |
| `{"command": "status"}`   | No change.                                                               |

Each returns `{"running": bool, "velocities": {...}}`. In streamed mode the
result also has:

- `last_error`, the error of the last failed move. The service clears it when
  the next move starts, and on `start`.
- `waiting_for_neutral`, which is `true` while the service is started and,
  after a failed move, waits for the one-second cooldown or for every axis to
  return inside the deadband before it starts another move. A UI can show "a
  move failed; return the input to center" while it is `true`. After a failure
  that stopped the service, `running` is `false`, and the user has to send
  `start`.
- `collision_check`: `"off"`, `"no move yet"`, or the numbers of geometries
  that the check of the last move found, as
  `{"arm_geometries": n, "fixed_geometries": n}`.

Repeating `start` or `stop` is a no-op. A command map with no `command` key
returns `{"velocities": {...}}`.

The engaged state lives only in the running service. Any reconfigure of the
jog service or of its dependencies rebuilds it, and it comes back in the state
`auto_start` sets. A service that shares the arm must configure
`auto_start: false` so a rebuild never hands the arm back to the SpaceMouse.
In streamed mode `auto_start` is `false` unless the config sets it, and a
rebuilt service starts no move until it has seen every axis inside the
deadband for 300 ms, so a deflection that the user holds through the rebuild
moves nothing. That holds for an input controller that repeats a held value,
as `viam:spacemouse:controller` does. A controller that sends an event only
when a value changes says nothing about a held deflection after a rebuild, and
the arm then moves at the next change of that value.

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
- With the collision check on, the arm has a frame in the machine's frame
  system. See [Collision check](#collision-check).
- With the collision check on, the frame system also has geometry on the arm
  and at least one geometry beside the arm, or `streamed_allow_empty_world`
  is `true`.
- With the input timeout on, the input controller repeats the value of an axis
  that the user holds deflected, more often than `input_timeout_ms`. The
  `viam:spacemouse:controller` model repeats it every 100 ms for as long as
  its read loop runs and the device keeps reporting. For a controller that
  sends an event only when a value changes, set `input_timeout_ms` to `0`, or
  the arm stops while the user holds a steady deflection.

The arm module compares the first point of a streamed move with the arm's
joint positions, and the Universal Robots module accepts a difference of up to
`reject_move_request_threshold_deg`. The service starts each move at the joint
positions that it has just read, so a small value is enough. The value is also
the largest jump that the module would accept at the start of a move, so keep
it small.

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
`streamed_max_joint_acc_degs_per_sec2`. The service plans to 99% of the velocity
cap and 98% of the acceleration cap, so that no trajectory point is exactly at
a limit that the arm rejects. With the defaults, a joint at the
velocity cap takes 0.5 s to stop.

After the user releases the input, the arm first executes the points it
already has and then brakes. With the default caps of 30 deg/s and 60 deg/s²
and the default runway, a joint at the velocity cap travels up to about 12.6
degrees after the release. With a velocity cap of 10 deg/s it travels about
2.5 degrees. Lower `streamed_max_joint_vel_degs_per_sec` where the arm has to
stop short. While the arm brakes it holds the proportion
between its joints, not the line, so from a fast jog the arm's end can leave
the line by a few millimeters. A joint that nears its limit brakes on its own
so that it stops before the limit, and the arm's end leaves the line then too.

At a singularity, such as a Universal Robots arm's wrist with joint 5 at zero,
some directions need joint motion that the solver damps. The arm's end then
moves slower than commanded, and it can leave the commanded line and turn by a
few degrees. Jog away from the singularity before a move that has to be
straight.

Each axis is zero inside `deadband`. An axis that rests slightly off center
does not move the arm while the user deflects another axis.

`max_joint_vel_degs_per_sec` is not used in streamed mode. `tick_hz` sets only
how often the service checks for a deflection that starts a move.

The arm executes points as it receives them, and it faults if it runs out of
points while the move is open. The service therefore keeps the arm supplied
`streamed_runway_ms` ahead of the point that the arm has reached. It finds
that point by reading the arm's joint positions 20 times a second, so the
supply follows the arm and not the clock, and an arm that runs slow does not
build up a backlog of motion. The arm answers a change of the input after
about `streamed_runway_ms`. Raise the value if moves fail because the arm ran
out of points.

### When the arm stops

The arm brakes to rest, and the service closes the streamed move, when:

- the user releases the input;
- no event has arrived for a deflected axis for `input_timeout_ms`, which is
  what the service sees when the input controller or the connection to it
  hangs. The service times each axis on its own, so events on one axis do not
  keep another axis's stale value alive;
- the input controller reports a disconnect;
- the service receives the `stop` command, which returns once the arm has
  finished the move;
- the service closes or is reconfigured.

When the commanded motion has no solution, the arm brakes to rest and stays
there for as long as the deflection lasts, and the service logs a warning. That
happens at the edge of the arm's reach, at a joint limit, and where the
solution would jump to another configuration of the arm. A deflection in
another direction moves the arm again.

### Collision check

Streamed mode does not plan through the motion service, so the service checks
collisions itself. When a move starts, the service reads the machine's frame
system. For every trajectory point it then computes the geometries of the arm
and of every frame mounted on the arm, such as a gripper or a camera, at two
sets of joint positions: where the next point puts the arm, and where the arm
comes to rest if it brakes from there. If a geometry would come within
`streamed_collision_margin_mm` of another geometry of the frame system, or of
another part of the arm, the service refuses the motion. The arm brakes to
rest ahead of the obstacle and stays there while the deflection lasts, and the
service logs a warning that names the two geometries. A deflection that keeps
the two at least as far apart moves the arm again.

A pair of geometries that is already closer than the margin when a move starts
may not come closer than it is then, less 0.1 mm. The arm can slide along the
obstacle and back away from it. An arm that the check has held at an obstacle
therefore stays held in the next move, whatever the joint readings at its
start. Only a pair that intersects when the move starts is not checked during
that move, as in the motion service's planning: neighboring links of an arm
can overlap by design.

The service logs how many geometries it found on the arm and beside it when
that changes from one move to the next, and `status` reports the numbers. No
move starts, and the error says why, when:

- the arm has no frame in the frame system;
- the check finds no geometry on the arm or mounted on it;
- the check finds no geometry beside the arm's, unless
  `streamed_allow_empty_world` is `true`.

The check has these limits:

- It sees only the geometries in the frame system. An obstacle with no frame
  and geometry in the machine's config is not seen. Check the numbers in
  `status` against the cell.
- The service reads the frame system once, at the start of each move: the
  obstacles, the positions of other components, and the shape of the gripper
  as it is then. It treats everything that is not on the arm as standing still
  for the length of the move. A gripper that opens during a move keeps the
  shape it had at the start.
- A pair that intersects at the start of a move is not checked. A gripper
  whose geometry starts inside the table's can be pushed further into it.
- It checks single sets of joint positions, not the sweep between them. The
  margin on both sides of an obstacle makes up for that at the default caps.
  With a margin of a millimeter or two, a thin obstacle can be missed.

`streamed_collision_check: false` turns the check off.

### When a move fails

The service ends the move and calls `Stop` on the arm when:

- the arm reports an error, for example because it rejected a trajectory point
  or ran out of points;
- the arm is more than `streamed_max_lag_ms` behind the trajectory's clock,
  which means that it is not running at full speed. The time that the arm
  takes to start on the move does not count, up to
  `streamed_start_allowance_ms`. An arm that does not start at all is
  therefore stopped after the two times together, 700 ms with the defaults.
  The service takes the arm to have started when a joint is 0.2 degrees from
  where it began;
- the arm's joint positions are more than 2 degrees from every point that the
  arm can have reached;
- reading the arm's joint positions fails three times in a row, or takes
  longer than 350 ms.

The service calls `Stop` before it waits for the streamed call to return, and
it waits no longer than 2 s for that. `status` then reports the error in
`last_error`, and the service logs it. When the arm reported the error, the
service stays started, because the arm also ends a move when something bumps
it, and the user is at the controls. The arm moves again after one second,
once every axis of the input has been back inside the deadband. After any
other failure the service stops as if it had received the `stop` command:
`status` reports `"running": false`, and the arm moves again only after the
`start` command and only after every axis has been back inside the deadband.
Either way, a deflection that the user has held through the failure moves
nothing.

When a move cannot start, for example because the arm's joint positions cannot
be read, the service stays started. It waits one second and for the input to
return to neutral before it tries again.

When the arm refuses a move because another client's move is running, with
the error `an actuation is already in progress`, the service does not call
`Stop`, because a stop would end the other client's move. It records the error
in `last_error`, stays started, and waits one second and for the input to
return to neutral before it tries again. The arm refuses within a round trip
of the start of the move, so the service treats the error so only when the
arm ends the move within 200 ms of the first trajectory point. A move that the
arm has kept open longer is the service's own, and the service calls `Stop`
when it ends with any error, this one included. Another client's move also
moves the arm, so the service can see the arm off its trajectory before the
refusal arrives. When a move fails in its first 200 ms for any reason, the
service therefore waits for the rest of those 200 ms for a refusal before it
calls `Stop`.

A move that ends before the arm has received any of its trajectory points ran
nothing of the service's, so the service never calls `Stop` for it, and treats
the error above as a refusal whenever it arrives. The 200 ms assume a round
trip to the arm well under that. Over a slower link, such as a remote part
reached over WebRTC, a refusal that arrives after the arm has received points
is taken for a failure of the service's own move, and the stop then ends the
other client's move.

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
