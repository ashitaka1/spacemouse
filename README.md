# spacemouse

Viam module exposing 3Dconnexion SpaceMouse devices as an `input_controller`,
with a sibling discovery service that enumerates connected devices.

## Models

### `viamdemo:spacemouse:controller` (input_controller)

Config:

```json
{
  "name": "my-spacemouse",
  "api": "rdk:component:input_controller",
  "model": "viamdemo:spacemouse:controller",
  "attributes": {
    "vendor_id": "256f",
    "product_id": "c63a"
  }
}
```

| field        | required | notes                                                       |
|--------------|----------|-------------------------------------------------------------|
| `vendor_id`  | yes      | USB vendor ID in hex (`"256f"` or `"0x256f"`).              |
| `product_id` | yes      | USB product ID in hex.                                      |
| `serial`     | no       | HID serial number — needed to disambiguate identical twins. |
| `device_path` | no      | OS path of the device's HID interface, such as `/dev/hidraw3`. Overrides `serial`. |

Run the discovery service once to find the IDs for the device plugged in.
Without `device_path`, the controller opens the first connected device whose
IDs, and serial if set, match. Two identical devices that report no serial,
such as two 3Dconnexion Universal Receivers, cannot be told apart that way, so
set `device_path` by hand for each. The OS can number those paths again when
a device or the host restarts, and the config then has to be updated.
Axis values are normalized to `[-1, 1]`. The controller sends a
`PositionChangeAbs` event when an axis value changes, and repeats the value of
an axis that is held deflected every 100 ms. The repeat runs on the read
loop's clock, so a consumer can tell a steady hold from a read loop that has
stopped. A device that sends no report for 500 ms counts as disconnected, and
the controller then sends zero for every axis and a `Disconnect` event.
The controller retries a device that it cannot open every 250 ms. It logs a
warning for each new error, not for each retry, and logs at info level when the
device opens after a failure.

### `viamdemo:spacemouse:discovery` (discovery service)

Returns one suggested `input_controller` config per connected supported
device. The config identifies the device by `vendor_id`, `product_id` and
`serial`, not by a path such as `/dev/hidraw0`, because the OS numbers those
paths again when the device or the host restarts. Useful during setup to see
what the host currently sees without having to run `lsusb`.

### `viamdemo:spacemouse:jog` (generic service)

Jogs an arm's end effector from a 6-axis input_controller via the motion
service's teleop pipeline. TCP speed is bounded directly by
`translation_mm_per_sec` and `rotation_deg_per_sec`.

For an arm that stops between the teleop pipeline's moves, such as a Universal
Robots arm, set `streamed` to `true`. The service then drives the arm with one
continuous streamed move for each jog. A Universal Robots arm's config must set
`reject_move_request_threshold_deg` for that.
In streamed mode the service checks each step for collisions against the
machine's frame system, treats an axis that sends no event for 300 ms as
released, and starts only on the `start` command unless `auto_start` is set.

The arm faces its base frame's +x. `operator_position` says where the operator
stands: `"behind"` the arm, the default, where cap forward is base +x and cap
right is base −y, or in `"front"` of it, facing it, where cap forward is
base −x and cap right is base +y. The cap's tilts turn the tool about the same
horizontal directions, and the twist turns it about its own axis. With a
`gripper` set, every rotation pivots at the gripper's frame, so the point that
the frame marks, such as the jaws' tips, stays put.

See [TELEOP.md](TELEOP.md) for config, tuning, streamed mode, and a speed-knob
table (careful alignment vs. general vs. rapid repositioning).

## Host setup

Requires `hidapi` (Linux) or `hidapi` from Homebrew (macOS):

```sh
# Linux
sudo apt install libhidapi-hidraw0 libhidapi-libusb0

# macOS
brew install hidapi
```

Linux also needs a udev rule so a non-root `viam-server` can open the HID
device. Save to `/etc/udev/rules.d/99-spacemouse.rules` and reload:

```
KERNEL=="hidraw*", ATTRS{idVendor}=="256f", MODE="0660", GROUP="plugdev"
KERNEL=="hidraw*", ATTRS{idVendor}=="046d", MODE="0660", GROUP="plugdev"
```

## Build

```sh
make setup          # go mod tidy
make build          # bin/spacemouse
make test           # go test ./...
make module.tar.gz  # packaged module for upload
```

## Adding a new device

Add one entry to `deviceTable` in `spacemouse/devices.go`. Cross-reference
PySpaceMouse's `devices.toml` and `spacenavd`'s `src/dev.c` for VID/PID,
report layout, and scale. If the core read loop needs to change to support
a model, redesign the table struct — don't fork the reader.
