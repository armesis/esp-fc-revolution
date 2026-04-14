# Development

## Compile code

```
pio run -e lolin32
```

## Merge image

This step is only required to prepare single image to upload through User Interface, like Web UI or Firmware flasher for ESP32 based chips.
```
python3 ~/.platformio/packages/tool-esptoolpy/esptool.py --chip ESP32 merge_bin -o .pio/build/lolin32/firmware_full.bin --target-offset 0x1000 --flash_mode dio --flash_freq 80m --flash_size 4MB 0x1000 .pio/build/lolin32/bootloader.bin 0x8000 .pio/build/lolin32/partitions.bin 0xe000 ~/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin 0x10000 .pio/build/lolin32/firmware.bin
```

## Flash device

```
pio run -e lolin32 -t upload
```

For ESP32 chip it expands to:
```
python3 ~/.platformio/packages/tool-esptoolpy/esptool.py --chip esp32 --port "/dev/ttyUSB0" --baud 921600 --before default_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 4MB 0x1000 .pio/build/lolin32/bootloader.bin 0x8000 .pio/build/lolin32/partitions.bin 0xe000 ~/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin 0x10000 .pio/build/lolin32/firmware.bin
```

To flash merged file 

```
python3 ~/.platformio/packages/tool-esptoolpy/esptool.py --chip esp32 --port "/dev/ttyUSB0" --baud 921600 --before default_reset --after hard_reset write_flash -z --flash_mode dio --flash_freq 80m --flash_size 4MB 0x1000 .pio/build/lolin32/firmware_full.bin
```

## Run unit tests

```
pio test -e native
```

## Build SITL With CMake (Linux host)

This path builds `espfc_sitl` using CMake + system compiler instead of PlatformIO.

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

Run:

```
./build/espfc_sitl
```

Notes:

- CMake fetches `ArduinoFake` automatically from GitHub (tag `0.4.0`) on first configure.
- For offline/reproducible builds, set `-DESPFC_SITL_FETCH_ARDUINOFAKE=OFF` and place ArduinoFake sources at `third_party/ArduinoFake`.
- SITL serial map:
  - `SERIAL_UART_0`: `SERIAL_FUNCTION_TELEMETRY_MAVLINK` over UDP.
  - `SERIAL_UART_1`: `SERIAL_FUNCTION_MSP` over Linux PTY (for Betaflight Configurator / MSP CLI).
- MAVLink UDP supports multiple peers (for example Gazebo bridge + QGroundControl at the same time).
- HIL sensor/input override is enabled by default for SITL (`ESPFC_MAVLINK_HIL_DEFAULT=1`), while embedded targets keep normal hardware IO unless this macro is enabled.
- Default UDP bind port is `14560`.
- Optional environment overrides:
  - `ESPFC_SITL_UDP_BIND` (default `14560`)
  - `ESPFC_SITL_UDP_REMOTE_HOST` (default: learn peer from first inbound packet)
  - `ESPFC_SITL_UDP_REMOTE_PORT` (default `14540`)
  - `ESPFC_SITL_MSP_LINK` (default `/tmp/espfc_msp`, symlink to the live slave PTY)
- Implemented MAVLink v1 scope:
  - inbound:
    - `HIL_SENSOR (107)`
    - `RC_CHANNELS (65)`
    - `MANUAL_CONTROL (69)`
    - `COMMAND_INT (75)` for nav commands (`MAV_CMD_NAV_TAKEOFF`)
    - `COMMAND_LONG (76)` with:
      - `MAV_CMD_SET_MESSAGE_INTERVAL`
      - `MAV_CMD_COMPONENT_ARM_DISARM`
      - `MAV_CMD_NAV_TAKEOFF`
    - `PARAM_REQUEST_LIST (21)`, `PARAM_REQUEST_READ (20)`, `PARAM_SET (23)`
  - outbound:
    - `HEARTBEAT (0)`
    - `SYS_STATUS (1)`
    - `ATTITUDE (30)`
    - `HIL_ACTUATOR_CONTROLS (93)`
    - `COMMAND_ACK (77)`
    - `PARAM_VALUE (22)`

MSP / Betaflight usage:

1. Start SITL:

```
./build/espfc_sitl
```

2. In another terminal, inspect the PTY link:

```
ls -l /tmp/espfc_msp
```

3. Connect Betaflight Configurator to `/tmp/espfc_msp` at `115200` baud.

Optional MSP smoke test (without Configurator):

```
stty -F /tmp/espfc_msp raw -echo -icanon min 0 time 1
printf '$M<\x00\x01\x01' > /tmp/espfc_msp
timeout 1 head -c 48 /tmp/espfc_msp | xxd -p
```

Expected output starts with `244d3e` (`$M>` response).

QGroundControl usage:

1. Keep SITL and Gazebo bridge running.
2. In QGC, configure a UDP link that listens/binds on `14660` (launcher default QGC port). SITL itself binds `14560`.
3. QGC should receive `HEARTBEAT` and can send `COMMAND_LONG` arm/disarm.
4. Arm/disarm commands are acknowledged with `COMMAND_ACK`.
5. For joystick-driven RC from QGC, run bridge with `--no-rc` so fixed bridge RC does not override `MANUAL_CONTROL`:

```
./build/espfc_gz_bridge --no-rc
```
6. Guided takeoff is supported in SITL/HIL:
   - QGC sends `MAV_CMD_NAV_TAKEOFF` (via `COMMAND_INT` or `COMMAND_LONG`).
   - FC auto-arms (if armable), drives throttle to climb to target altitude, then holds altitude.
   - Large manual stick movement cancels scripted takeoff control.

If QGC shows `MAV_CMD_COMPONENT_ARM_DISARM command denied`:

1. Rebuild and relaunch SITL so recent arming-path fixes are active:

```
cmake --build build -j
./build/espfc_sitl
```

2. Keep bridge sensor stream active (IMU/HIL) before arming.
3. Prefer `--no-rc` on bridge when you want QGC to own control input.
4. Arm denial reason bitmask is returned in `COMMAND_ACK.result_param2` (remaining arming-disabled flags).

If QGC Fly view shows disabled Takeoff and flight mode stuck as `PreFlight`:

1. Ensure only one SITL process is running:

```
pkill -f './build/espfc_sitl'
./build/espfc_sitl
```

2. Watch SITL startup logs:
   - you should see `SerialUdp listening on UDP 14560` (or your override port).
   - if bind fails, SITL now prints `SerialUdp bind(...) failed`.
3. Reconnect QGC after SITL restart so it re-creates the vehicle from fresh heartbeat data.
4. Use current SITL build (`cmake --build build -j`) which advertises PX4-compatible heartbeat/custom mode for guided UX.

One-command launcher:

```
./sim/launch_all.sh
```

Useful variants:

```
# QGC ownership of RC input (default mode)
./sim/launch_all.sh --mode qgc

# Autonomous RC test (bridge sends RC + auto-arm)
./sim/launch_all.sh --mode autoarm --rc-throttle 1200 --auto-arm-after 4
```

## Gazebo Bridge (SITL)

`espfc_gz_bridge` connects Gazebo sensor topics to `espfc_sitl` MAVLink UDP and publishes motor commands back to Gazebo.

Build:

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

Run ESP-FC SITL:

```
./build/espfc_sitl
```

Run bridge (second terminal):

```
./build/espfc_gz_bridge
```

Default UDP wiring:

- bridge sends to `127.0.0.1:14560` (ESP-FC SITL bind port)
- bridge listens on `14540` for actuator responses

Default topic wiring:

- IMU: `/world/default/model/my_drone/link/base_link/sensor/imu_sensor/imu`
- Magnetometer: `/world/default/model/my_drone/link/base_link/sensor/magnetometer_sensor/magnetometer`
- Air pressure: `/world/default/model/my_drone/link/base_link/sensor/air_pressure_sensor/air_pressure`
- Motor command: `/my_drone/command/motor_speed`

Manual motor spin test (Gazebo only, bypass FC):

```
gz topic -t /my_drone/command/motor_speed -m gz.msgs.Actuators \
  -p 'velocity: 200 velocity: 200 velocity: 200 velocity: 200'
```

To spin via FC, keep RC throttle low at startup and arm after startup delay:

```
./build/espfc_gz_bridge --rc-throttle 1200 --auto-arm-after 4
```

If you see `bind: Address already in use`, another bridge process is still running on UDP `14540`.

If your model/world names differ, override topics at runtime:

```
./build/espfc_gz_bridge \
  --imu-topic <imu_topic> \
  --mag-topic <mag_topic> \
  --pressure-topic <pressure_topic> \
  --motor-topic <motor_topic>
```

RC defaults are fixed values (`roll=1500`, `pitch=1500`, `throttle=1000`, `yaw=1500`, AUX low).
You can override channels from CLI (for example `--rc-throttle`, `--rc-aux1` ... `--rc-aux4`).

## MAVLink Roadmap

Planning and scope for unified MAVLink support across SITL/HITL/embedded is tracked in:

- `docs/mavlink-roadmap.md`

## Docker

If you don't want to install PlatformIO

```
docker-compose run pio <pio command>
```

examples

```
docker-compose run pio pio run -e lolin32
docker-compose run pio pio test -e native
```
Keep in mind, that to be able to flash device, additional effort is required as by default docker is isolated enviroment devices are't accessible.

## VSCode

This project is based on [platformio](https://platformio.org/), it is recommended to install it as VSCode IDE extension.

1. if you don't have VSCode yet? visit https://code.visualstudio.com/download
2. then install https://platformio.org/install/ide?install=vscode
