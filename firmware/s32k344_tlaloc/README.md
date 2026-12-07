# Tlaloc base firmware: NXP S32K344

This firmware runs on Tlaloc, the NXP S32K344 board of the mobile base. The ROS 2 package `tlaloc_mqtt_bridge` talks to it
over MQTT on the robot's internal Ethernet network.

## What it does (current version: v32, 1-Dec-2026)

| MQTT topic | Direction | Rate | Content |
|---|---|---|---|
| `tlaloc/encoders` | base → NUC | every 20 ms | Counts of the 4 Omron encoders (FL, FR, RL, RR), `uptime_ms` taken at the moment of the reading, `boot_id` |
| `tlaloc/imu` | base → NUC | polled every 100 ms | MPU6500 accelerometer and gyro |
| `tlaloc/status` | base → NUC | every 1 s | online, motors enabled, e-stop state, battery (`batt_mV`, `batt_src`, `batt_rc_mV`, `batt_adc_inst_mV`) |
| `tlaloc/cmd_vel` | NUC → base | 20 Hz from ROS | `vx, vy, wz`, sequence number and `valid_ms` (default 300 ms) |

- **Motion:** mecanum inverse kinematics (`mecanum.c`) → wheel speeds → RoboClaw drivers
  (`roboclaw.c`, `motor_output.c`). A command expires after its validity window, and a new
  sequence is accepted only after 1 s without commands, so old or repeated messages cannot move
  the robot. Wheel speed is limited to 12 rad/s.
- **E-stop:** the NC contact is read on PTE23. The firmware starts in stop and only releases it
  after reading the pin.
- **Battery:** ADC divider on PTA13, with the RoboClaw voltage as a fallback (`bateria.c`).
- **Debug console:** UART6 at 115200 baud.

The version history is in the header comment of `src/main.c` (v28–v32: IMU recovery, encoder
remapping after the robot was flipped, timestamping the encoder reading, battery fallback).

## Network and credentials

`src/tlaloc_network_config.h` selects the network profile. With `TLALOC_RED_NUC = 1` (default) the
board uses `192.168.50.200/24` and the broker on the NUC at `192.168.50.122:1883`.

`TLALOC_MQTT_PASS` is the placeholder `CAMBIAR_ANTES_DE_COMPILAR`. Set it to the password of the
MQTT user `tlaloc` before building. The real value is not published.

## Files

| Path | Written by | Content |
|---|---|---|
| `src/main.c`, `mecanum.*`, `odometria.*`, `omron_encoders.*`, `mpu6500.*`, `roboclaw.*`, `motor_output.*`, `bateria.*`, `tiempo.*`, `tlaloc_netif.*`, `tlaloc_config.h`, `tlaloc_network_config.h` | Team | Application |
| `src/lwip_core/`, `stacks/` | lwIP project (vendor/open source) | TCP/IP stack and MQTT client, not written by the team |
| `src/lwip_config/`, `lwip_referencia/` | lwIP configuration headers | Adapted from the NXP/lwIP examples |
| `board/`, `generate/`, `*.mex`, `Clock*.txt` | NXP Config Tools (generated) | Pins, clocks, Ethernet, UART configuration |
| `RTD/` | NXP | Real-Time Drivers (vendor code) |

## Build

1. Open NXP S32 Design Studio for S32 Platform and import this folder as an existing project.
2. Set `TLALOC_MQTT_PASS` in `src/tlaloc_network_config.h`.
3. Select `Debug_FLASH`, run **Clean**, then **Build**, and flash with the configuration in
   `Project_Settings/Debugger`.

Compiled output (`Debug_*`) was removed from this archive, as the submission rules require.
