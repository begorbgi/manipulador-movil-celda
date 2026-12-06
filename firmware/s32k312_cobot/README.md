# Cobot arm firmware: NXP S32K312MINI-EVB

This is the firmware that runs on the arm in the final system. The ROS 2 node `brazo_nxp`
(`tlaloc_ws/src/tlaloc_navegacion`) talks to it over the board's USB serial port.

## What it does

- Drives the 4 SteadyWin GIM8108-48 motors over CAN (FlexCAN0, 500 kbit/s, CANSimple/ODrive-style
  protocol, motor IDs 1–4 = q1–q4) and holds them in position as soon as they are detected.
- **Kinematics on the board:** `XYZ <x y z mm>` and `Q <q1 q2 q3>`. The gripper is always kept
  parallel to the floor, so the NXP computes q4.
- **Collision protection:** every move is simulated before it starts (arm and gripper against the
  floor, pedestal, shoulder and link 2, using the CAD tables in `src/cobot_geometria.h`), and it is
  monitored at 50 Hz while moving.
- **Homing with 4 Hall sensors** (J4 → J3 → J2 → J1). The magnets mark the working pose.
- Gripper control, gravity compensation (`GRAVEDAD ON`) and minimum joint speed (`VELMIN`).
- **Safety:** latched stop (SW2 or `!` / command), re-arm (SW3 or `REARMAR`), communication
  watchdog, and status LEDs (green = ready, blue = moving, red = stop / watchdog / fault). A stop
  holds the joints, it never releases them.
- Telemetry (`@E`) with the position and state of each motor.

## Interface used by ROS 2

- UART6 (USB of the board), **460800 baud, 8N1**.
- Text commands. Verified frames are `$comando*HH`, where `HH` is the hex XOR of the characters
  between `$` and `*`. A frame with a wrong checksum is rejected.
- Commands sent by `brazo_nxp` / `rutina`: `pinza abrir|cerrar`, `homing todos`, `ir trabajo`,
  `xyz <x y z>`, `q <q1 q2 q3>`, `gravedad on|off|carga <kg>`, `paralelo on|off`, `velmin`,
  `!` (stop and hold) and `rearmar`.

## Files

| Path | Written by | Content |
|---|---|---|
| `src/main.c` | Team | The whole application, organized in numbered sections (see the header of the file) |
| `src/cobot_geometria.h` | Team | Collision-model tables taken from the CAD |
| `src/steadywin_diag.c/.h` | Team | Motor diagnostics helpers |
| `board/`, `generate/`, `*.mex`, `Clock*.txt` | NXP Config Tools (generated) | Pins, clocks, CAN, UART, PIT configuration |
| `RTD/` | NXP | Real-Time Drivers (vendor code, not written by the team) |
| `bringup_tests/` | Team | Logs and notes from the first motor bring-up (Oct-2026, `CAN_MOTOR2` test console). They are kept as test evidence only. The console described there is the early version, not the final firmware. |

## Build

1. Open NXP S32 Design Studio for S32 Platform and import this folder as an existing project.
2. Select the `Debug_FLASH` configuration, run **Clean**, then **Build**.
3. Flash with the debugger configuration in `Project_Settings/Debugger`.

Compiled output (`Debug_*`) was removed from this archive, as the submission rules require.
