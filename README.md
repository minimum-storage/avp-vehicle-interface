# AVP Vehicle Interface (ROS 2 + SocketCAN)

An Autoware-compatible **vehicle interface** that turns Autoware control commands
into CAN frames, plus a **mock drive-by-wire car** on the other end of a virtual
CAN bus. It's a small version of the layer that sits between Autoware and a real
vehicle such as a StreetDrone-converted Renault Twizy.

```
 Autoware (or demo_drive.py)                                 mock_vehicle_node
 ───────────────────────────                                 ─────────────────
 /control/command/control_cmd ─┐                        ┌─▶ gear interlock
 /control/command/gear_cmd   ──┤   vehicle_interface    │   accel / steer-rate limits
                               ├──▶  0x100 CMD_DRIVE ───┤   watchdog
 /vehicle/status/velocity  ◀───┤                        │   kinematic bicycle model
 /vehicle/status/steering  ◀───┤◀── 0x200 FB_SPEED ◀────┤   /mock_vehicle/odom + TF
 /vehicle/status/gear      ◀───┘◀── 0x201 FB_STEER ◀────┘
                                    (vcan0, SocketCAN)
```

## Why it's interesting

**Reversing is handled properly.** Autoware expresses reverse as a *negative*
velocity plus `GearCommand::REVERSE`, and it expects `VelocityReport` to be
negative while reversing. Drive-by-wire hardware usually takes and reports speed
as a *magnitude* and gets the direction from the gear. This interface:

- sends `|v|` on the wire, with direction taken from the gear the car has **actually
  engaged** (not the gear that was requested);
- holds the speed at 0 if Autoware's velocity sign disagrees with the engaged gear
  (for example, Autoware wants −1 m/s but the shift hasn't finished yet);
- re-signs the speed feedback using the gear report, so Autoware sees −1.0 m/s
  while reversing instead of +1.0.

If that conversion is wrong, Autoware's longitudinal controller fights the car,
which is a common reason reverse manoeuvres fail.

**Other safety and robustness features**
- Command watchdog on both ends: if commands go stale, the car brakes to a stop.
- The car refuses a gear change unless it's stopped, and reports the refusal with a flag.
- Every frame carries a rolling counter and an XOR checksum. Corrupt or invalid frames are dropped.
- Signals saturate instead of overflowing. Steering is clamped to `max_steer_rad`.
- The pure conversion logic lives in headers and is covered by gtests.

## CAN protocol

| ID    | Direction | Bytes | Signal | Type / scale |
|-------|-----------|-------|--------|--------------|
| 0x100 | ROS → car | 0-1 | steer cmd | int16, 0.001 rad (+ left) |
| | | 2-3 | speed cmd (magnitude) | uint16, 0.01 m/s |
| | | 4 | accel limit | uint8, 0.05 m/s² |
| | | 5 | gear cmd | 0 P, 1 R, 2 N, 3 D |
| 0x200 | car → ROS | 0-1 | speed (magnitude) | uint16, 0.01 m/s |
| | | 2 | gear (actual) | as above |
| | | 3 | flags | bit0 shift refused, bit1 cmd timeout, bit2 bad frame |
| 0x201 | car → ROS | 0-1 | steer angle | int16, 0.001 rad |

All frames: byte 6 = 4-bit rolling counter, byte 7 = XOR of bytes 0–6.

## Run it (Ubuntu 24.04 + ROS 2 Jazzy, WSL2 works)

```bash
./install_deps.sh                 # apt installs Autoware msgs + can-utils, creates vcan0 (sudo)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
colcon test && colcon test-result --verbose
source install/setup.bash
```

In three terminals:

```bash
ros2 launch avp_vehicle_interface vehicle_interface.launch.py
ros2 run avp_vehicle_interface demo_drive.py
candump vcan0                     # watch the raw frames
```

To view it in RViz, run `rviz2`, set the fixed frame to `odom`, and add **TF** and
**Odometry** (`/mock_vehicle/odom`).

`vcan0` doesn't survive a WSL restart. Re-create it with
`src/avp_vehicle_interface/scripts/setup_vcan.sh`.

## Layout

```
src/avp_can_protocol/        header-only frame encode/decode + SocketCAN RAII wrapper (+ gtests)
src/avp_vehicle_interface/
  include/.../gear_logic.hpp Autoware signed-velocity <-> magnitude+gear conversion (+ gtests)
  src/vehicle_interface_node.cpp
  src/mock_vehicle_node.cpp
  scripts/demo_drive.py      scripted forward → refused shift → reverse park → PARK
  launch/, config/params.yaml
```

## Next steps

- Plug it into Autoware's planning simulator in place of `simple_planning_simulator`.
- Add `ControlModeReport`, turn indicators and hazard lights (more Autoware vehicle topics).
- Add a steering ratio (steering wheel angle vs tire angle) and use `heading_rate` in `VelocityReport`.
- Describe the protocol in a DBC file and decode it with `cantools`.
