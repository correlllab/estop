# estop

ROS 2 package to bridge an Arduino-based emergency stop button to:

- ROS 2 topics:
  - `/estop/triggered` (`std_msgs/Bool`)
  - `/estop/plugged_in` (`std_msgs/Bool`)
- Optional raw CycloneDDS topic:
  - `h12/estop_status_raw`
    - type `h12.estop.EstopStatusRaw`
    - fields: `triggered` (`bool`), `plugged_in` (`bool`), `sequence_id` (`int`), `stamp_ms` (`int`, epoch time)

## Behavior

- Continuously attempts to connect to `/dev/ttyACM0` (configurable).
- Parses serial lines from Arduino in format `ESTOP,0` / `ESTOP,1`.
- Publishes status at fixed rate (`100 Hz` default) even when disconnected.
- Publishes nothing while it is connected but has not yet read the button's state for
  `state_debounce_sec`: after opening the port, which restarts the Arduino, that takes about 1.5 s.
  Lines from before the restart are thrown away.
- Applies software debounce (`state_debounce_sec=0.08` default) to suppress spurious state flip-flops.
- `plugged_in=false` when serial cannot be opened or data goes stale. Only a line that tells the button's
  state counts as data: a port whose baud rate another program has changed sends garbage.
- Applies startup stale grace (`stale_connect_grace_sec=1.5`) to avoid false stale warnings right after connect.
- NOTE: Fail-safe mode forces `triggered=true` while disconnected.

## Architecture

- `estop/serial_interface.py`: serial discovery, probe, parsing, stale handling, and reconnect.
- `estop/estop_node.py`: ROS 2 + raw DDS publisher only.
- `estop/serial_status_test.py`: standalone serial parser test executable.

## Arduino Firmware

Flash [arduino/estop_serial.ino](arduino/estop_serial.ino) to your UNO.

Default configuration:
- Digital pin: `13`
- Serial baud: `115200`
- Message format: `ESTOP,0|1`

## Dependencies

ROS dependencies are declared in `package.xml`.

Python runtime dependencies:
- required: `pyserial`
- optional for raw DDS publishing: `cyclonedds`

If you are using a venv without pip in this workspace, use `uv pip`:

```bash
uv pip install --python .venv310/bin/python pyserial cyclonedds
```

## USB Serial Access

Run the following command to grant the current user access to the serial port:

```bash
# allow current user to access USB serial devices
sudo usermod -a -G dialout $USER
# then log out and back in
```

## Build

From ros2 workspace root (one level above `src`):

```bash
colcon build --paths src/estop
source install/setup.bash
```

## Run

```bash
ros2 launch estop estop.launch.py
```

Or run node directly:

```bash
ros2 run estop estop_node
```

Override publish rate if needed:

```bash
ros2 run estop estop_node --ros-args -p publish_rate_hz:=200.0
```

If your wiring is noisy or the button bounces, increase debounce window:

```bash
ros2 run estop estop_node --ros-args -p state_debounce_sec:=0.15
```

If you see `package 'estop' not found`, source the workspace in the same shell you launch from:

```bash
cd /home/humanoid/ws_ctrl
source install/setup.bash
ros2 pkg list | grep '^estop$'
```

## Tests

The tests play the box on a scripted serial port, with no ROS and no hardware:

```bash
python3 -m pytest test
```

## Useful checks

```bash
ros2 topic echo /estop/triggered
ros2 topic echo /estop/plugged_in
```

If `raw_dds_enabled` is true and `cyclonedds` is installed, the node also writes raw DDS samples on `h12/estop_status_raw`.

## Raw CycloneDDS subscriber test

Run the ROS-side publisher first, then in another shell:

```bash
cd /home/humanoid/ws_ctrl
source install/setup.bash
ros2 run estop estop_raw_dds_subscriber
```

Optional topic override:

```bash
ros2 run estop estop_raw_dds_subscriber -- --topic h12/estop_status_raw
```

## Serial parser test (no ROS topics required)

This directly exercises estop serial discovery + parsing:

```bash
cd /home/humanoid/ws_ctrl/src/estop
conda deactivate
python3 scripts/estop_serial_test.py \
  --serial-port /dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_55338343539351817262-if00
```

This script is fully outside ROS 2 (no `ros2 run`, no workspace sourcing).

## Safe unique estop port selection

The node now supports robust matching with probe validation so it does not attach to the wrong serial device.

Without `serial_port` the node opens only ports of an Arduino UNO (`usb_vid` 9025, `usb_pid`
67; 0x2341 and 0x0043), and accepts one that emits `ESTOP,BOOT` or `ESTOP,0|1` (`require_estop_signature`).
**It must not open other devices' ports:** opening one sets its baud rate, also under a program that
is using it, and the H1-2's gripper boards then stop answering.

- Another board in the box, say after a repair: the node logs `NO ESTOP BOX FOUND` when it starts and
  every 10 s, with each port it left alone and its numbers. Give the box's as `usb_vid` and `usb_pid`.
- More than one UNO on the computer: give the box's `serial_number`, or `serial_port` with its
  `/dev/serial/by-id/` name.
- `usb_vid:=-1` and `usb_pid:=-1` without a `serial_number` try every serial port. Not with grippers connected.

Defaults tuned for unplug/replug robustness:

- `probe_timeout_sec=3.0`
- `publish_rate_hz=100.0`
- `line_stale_timeout_sec=0.1`
- `stale_connect_grace_sec=1.5`
- `stale_reopen_timeout_sec=3.0`
- `reconnect_interval_sec=1.0`

Example launch overrides:

```bash
ros2 run estop estop_node --ros-args \
  -p serial_port:=/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_XXXXXXXX-if00 \
  -p require_estop_signature:=true
```

or auto-discovery of another board (decimal ids):

```bash
ros2 run estop estop_node --ros-args \
  -p serial_port:="" \
  -p usb_vid:=6790 \
  -p usb_pid:=29987 \
  -p require_estop_signature:=true
```

## The simulators' estop box

`serial_port` may also be a pyserial URL (`socket://host:port`), opened with
`serial.serial_for_url` and probed like a serial device. The H1-2's RoboCasa and Isaac sims
serve the box's lines (`ESTOP,BOOT`, then `ESTOP,0|1` at 50 Hz) on
`socket://127.0.0.1:<15700 + ROS_DOMAIN_ID>`, and `golem_bringup`'s `h12_sim.launch.py`
points this node there, so the sim runs the same estop path as the real robot. ENTER on the
sim's terminal or in its viewer toggles the button.

```bash
ros2 run estop estop_node --ros-args -p serial_port:=socket://127.0.0.1:15701
```
