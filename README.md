# Autonomous pick-and-deliver cell: mecanum AMR with a 4-DOF cobot

> **Resumen en español.** El proyecto es un robot móvil autónomo (AMR) con ruedas mecanum y un brazo de 4 GDL que, sin intervención humana, toma una pieza en la mesa RECOGER, la lleva a la mesa del UR3 a unos 8 m, la deja, avisa a la celda por MQTT y regresa a INICIO. Todo corre a bordo: ROS 2 Jazzy en un Intel NUC, firmware propio en una NXP S32K344 (base) y una NXP S32K312 (brazo). Proyecto final de Sistemas Ciberfísicos (MR3002C), Equipo 3. Video del ciclo completo: https://youtu.be/X_Mj-QaKxaM. El reporte final en formato IEEE está en [`reporte/Reporte_final_Equipo3.pdf`](reporte/Reporte_final_Equipo3.pdf) (fuente LaTeX en [`reporte/`](reporte/)).
>
> | Carpeta | Qué hay |
> |---|---|
> | [`tlaloc_ws/`](tlaloc_ws/) | ROS 2: puentes MQTT, odometría, EKF, compuerta de movimiento, navegación, rutina, brazo y Optix |
> | [`hw03_ws/`](hw03_ws/) | ROS 2: cámara y triangulación de la pieza |
> | [`firmware/`](firmware/) | Firmware de la base (S32K344) y del brazo (S32K312) |
> | [`electronica/`](electronica/) | Alimentación, motores, sensores, paro de emergencia y red de la base |
> | [`pruebas/`](pruebas/) | Pruebas de banco, comunicación y EKF con datos crudos, scripts y gráficas |
> | [`brazo_modelo/`](brazo_modelo/) | Modelo del brazo en MATLAB y Simscape, y su ficha técnica |
> | [`seguridad_mqtt_tls/`](seguridad_mqtt_tls/) | Broker con TLS, usuarios y ACL, y su guía de pruebas |
> | [`vision_ml/`](vision_ml/) | Detector de personas con MobileNet-SSD (tarea previa) |
> | [`maps/`](maps/), [`scripts/`](scripts/), [`tools/`](tools/) | Mapa y zonas, arranque del sistema, herramientas |
> | [`docs/`](docs/) | Fotos, mapa y tomas de la cámara; CAD final del AMR en SolidWorks en [`docs/AMR_CADFinal/`](docs/AMR_CADFinal/) (ensamble `AMR.SLDASM`) y el mismo conjunto comprimido en `docs/AMR_Finalv1.zip`; CAD del brazo y la pinza en [`docs/Brazo_CAD/`](docs/Brazo_CAD/) (ensamble `Final_assembly.SLDASM`) |
> | [`reporte/`](reporte/) | Reporte final en formato IEEE: [PDF](reporte/Reporte_final_Equipo3.pdf) y fuente LaTeX |
>
> Licencia MIT (ver `LICENSE`). El código de terceros (lwIP, drivers de NXP) conserva su propia licencia.

![AMR con el brazo de 4 GDL](docs/fotos/foto_AMR_brazo_diagonal.png)

**Course:** Programming for Robotics, Final Project (Team 3)
**Team:** Juan Pablo Angulo Díaz, Rosalía Begoña Gutiérrez Ize, Jorge Eduardo Lerma Álvarez, Héctor Manuel Salazar Franco, Adriana Lizeth González Jiménez
**Robot:** mecanum AMR with an onboard 4-DOF cobot and a USB camera on the gripper
**Naming:** *Tlaloc* is the name of the base's NXP S32K344 board, not of the robot. That is why the base firmware, its MQTT topics (`tlaloc/*`) and the ROS 2 packages (`tlaloc_*`) carry that prefix.
**Software:** ROS 2 Jazzy on Ubuntu 24.04, running entirely on the robot's Intel NUC

> **Full uncut cycle (YouTube):** https://youtu.be/X_Mj-QaKxaM
>
> The 30-second demo video (`demo_30s.mp4`) is in the root of this repository.
> It shows one real cycle (pick at RECOGER → drive → drop at the UR3 → return) **sped
> up** so that the whole closed loop fits in 30 s. The real cycle takes about 9.5 minutes; the real
> timing of every step is in §3.1.

---

## Contents

1. [What we are delivering](#1-what-we-are-delivering)
2. [System architecture and why](#2-system-architecture-and-why)
3. [Justification of implementations (with measurements)](#3-justification-of-implementations-with-measurements) (incl. bench tests §3.8 and electronics §3.9)
4. [How it works and how to run it](#4-how-it-works-and-how-to-run-it)
5. [Known limitations and what we would do next](#5-known-limitations-and-what-we-would-do-next)
6. [Repository layout](#6-repository-layout)
7. [AI usage note](#7-ai-usage-note)
8. [Team contributions](#8-team-contributions)

---

## 1. What we are delivering

### 1.1 The problem

The lab has two tables about 8 m apart. On the first one (we call it **RECOGER**, "pick up") someone
places a small sand-blasted aluminium prism on a taped cross. On the second (**UR3**) a UR3 arm from
another team waits for the part. Our robot has to:

1. drive from its home spot (**INICIO**) to RECOGER without hitting chairs, walls or people,
2. line itself up with the table,
3. find where the part really is (people never place it exactly on the cross, and the robot never
   parks in exactly the same place twice),
4. grab it with the onboard arm,
5. carry it to the UR3 table and leave it there,
6. tell the rest of the cell that the part was delivered, and go back home.

All of it has to happen without a person correcting anything, using only the NUC on the robot.

### 1.2 Course topics we integrated

The topics are connected in one closed loop. The camera result changes where the arm goes, the
LiDAR changes how the base parks, and the arm state decides whether the base is allowed to move.

| Course topic | Where it lives in our system |
|---|---|
| **Autonomous Navigation (Nav2)** | SLAM map of the lab made with `slam_toolbox`, AMCL localization with the omni motion model, NavFn (A\*) global planner, MPPI controller in `Omni` mode, costmaps tuned for our footprint. |
| **ROS 2 Computer Vision** | `hw03_camera` publishes 1280×720 at 30 FPS with `qos_profile_sensor_data` and a compressed `image_transport` republisher. `hw_triangulation` locates the part in 3D from two views taken with the same camera, using background subtraction and sub-pixel image alignment. |
| **Microcontroller & Hardware Interfaces (Tlaloc ROS 2 interface)** | Firmware for both boards (`firmware/`): the NXP S32K344 on the base (MQTT over lwIP: encoders, IMU, status/e-stop, battery, velocity commands) and the NXP S32K312 on the arm (CAN motors, kinematics, collisions, Hall homing). On the ROS 2 side, our MQTT↔ROS 2 bridges and the serial bridge `brazo_nxp`. |
| *Digital twin (partial)* | The URDF includes the base, wheels, arm and camera. `union_joint_states` merges the real wheel joints and the real arm joints, so RViz2 shows the robot moving live with the real hardware. We do not have a physics simulation, so we only count this as a bonus. |

### 1.3 What it can do

- **Full cycle:** INICIO → RECOGER → camera → grasp → UR3 → drop → INICIO, started with one
  command (`rutina ciclo`) or remotely from the plant HMI (FactoryTalk Optix) over MQTT.
- **Park precisely at a table** using only the LiDAR. In our logs it ended within 3 mm of the
  target distance and within 0.5° of the table edge.
- **Correct the grasp from the camera.** It measures how far the part is from where it was taught.
  At the calibration pose two repeated runs agreed within 0.2 mm in X and 1.1 mm in depth.
- **Center itself sideways** with the mecanum wheels before taking the photos when it parked off to
  one side.
- **Check that the grasp worked.** After lifting, it looks at the table again. If the part is still
  there, it retries, up to 3 attempts. If it still fails, it stops at the table instead of driving
  to the UR3 empty-handed.
- **Stop safely.** The physical e-stop, a lost localization or a stale command all block the motors
  through a fail-closed safety gate. Pressing the e-stop also cancels the routine.
- **Report to the cell:** state at 2 Hz and a `PiezaEntregada` event the moment the arm is clear of
  the UR3 table.

### 1.4 What it cannot do (honestly)

- It needs a **pre-built map** and needs to start at INICIO. If someone pushes the robot by hand,
  AMCL has to be re-initialized (`/initialpose`).
- The camera calibration (backgrounds + reference grasp) is tied to the **lighting and the camera
  mount**. When the camera got bumped on 3-Dec we had to recalibrate (about 5 minutes).
- It knows one part type and one pick table. The detector is background subtraction, not a trained
  network, so a different object on the table would also be "the part".
- The part must be roughly on the cross. The correction is limited to 37 cm and the lateral
  centering to 12 cm.
- Nav2 runs on a dual-core i3. The controller sometimes drops below its 10 Hz target (see §3.2).
- Optix integration is tested at the protocol level (commands, state and delivery event all
  verified on the real broker), but we ran the demo cycles from the terminal.

### 1.5 Custom ROS 2 packages, nodes and launch files

**Workspace `tlaloc_ws`**

| Package | Node / file | What it does |
|---|---|---|
| `tlaloc_mqtt_bridge` | `encoder_bridge` | MQTT `tlaloc/encoders` → `/tlaloc/encoder_samples` |
| | `wheel_monitor` | Encoder counts → `/tlaloc/joint_states` (wheel angles/velocities); detects firmware reboots (`/tlaloc/encoder_session`) |
| | `imu_bridge` | MQTT `tlaloc/imu` → `/imu/data_raw` (+ gyro bias estimation while the wheels are still), `/tlaloc/imu_valid` |
| | `status_bridge` | MQTT `tlaloc/status` → `/tlaloc/status` and `/tlaloc/estop` (missing field = e-stop **active**) |
| | `battery_monitor` | Battery voltage (INA226) → `/tlaloc/battery` (`BatteryState`) and `/tlaloc/battery_level` (OK/BAJA/CRITICA) with hysteresis |
| | `cmd_vel_bridge` | `/tlaloc/cmd_vel_safe` → MQTT `tlaloc/cmd_vel` at 20 Hz with sequence number and 300 ms validity |
| `tlaloc_odometry` | `mecanum_odometry` | Mecanum forward kinematics → `/tlaloc/wheel/odom_raw`, `/tlaloc/odom_valid` |
| | `localization_supervisor` | Combines odom/IMU/EKF freshness → `/tlaloc/localization_valid` |
| | `motion_safety_gate` | Fail-closed gate: `/cmd_vel_nav` → `/tlaloc/cmd_vel_safe` only when ARMED, localized, e-stop released and commands fresh |
| | `config/ekf.yaml` | `robot_localization` EKF (wheel vx, vy + IMU yaw rate) |
| `tlaloc_bringup` | `launch/sensors.launch.py`, `localization.launch.py`, `motion.launch.py`, `description.launch.py` | Layered bringup of the base |
| | `urdf/tlaloc.urdf` | Base, wheels, IMU, LiDAR, cobot (4 revolute joints), camera |
| `tlaloc_navegacion` | `rutina` | The cell routine (state machine, services `/rutina/*`) |
| | `ajuste_mesa` | LiDAR line fit to dock in front of a table |
| | `brazo_nxp` | ROS 2 ↔ NXP S32K312 arm firmware over USB serial (checksummed text protocol) |
| | `optix_bridge` | ROS 2 ↔ FactoryTalk Optix over MQTT (`amr/comando`, `amr/estado`, `amr/pieza_entregada`) |
| | `filtro_cuerpo` | Removes LiDAR points that hit the robot's own arm/cables: `/scan_crudo` → `/scan` |
| | `union_joint_states` | Merges `/tlaloc/joint_states` + `/cobot/joint_states` → `/joint_states` |
| | `teleop_tlaloc`, `pgm2png`, `lidar_frente` | Tools (keyboard teleop, map export, LiDAR check) |
| | `launch/robot.launch.py` | Base + LiDAR + filter + `robot_state_publisher` + `ajuste_mesa` |
| | `launch/mapeo.launch.py` | Base + `slam_toolbox` (to build the map) |
| | `launch/navegacion.launch.py` | Base + map_server + AMCL + Nav2 + `rutina` (+ `optix_bridge` with `optix:=true`) |
| | `config/nav2_tlaloc.yaml`, `slam_tlaloc.yaml`, `zonas.yaml` | Nav2/SLAM parameters and named zones |
| `tlaloc_cobot` | `cobot_bridge` | **Legacy, not launched.** The first arm bridge, where the NUC computed the kinematics. It was replaced by `brazo_nxp` once the kinematics and collision checks moved into the NXP firmware. We left it in because the comparison in §3.5 refers to it. |

**Workspace `hw03_ws`** (our vision packages, started in HW03 and extended for this project)

| Package | Node / file | What it does |
|---|---|---|
| `hw03_camera` | `camera_node` | Logitech Brio 100 → `/camera/image_raw` (1280×720 MJPG, 30 FPS, fixed exposure/white balance/gain, auto-reconnect) |
| | `launch/camera.launch.py` | Camera + `image_transport republish` raw → compressed |
| `hw_triangulation` | `triangulation_node` | Two-shot triangulation: services `/triangulation/capture`, `/reset`, `/capture_background(_2)`; publishes `/triangulation/object_position` and `/triangulation/result_json` |
| | `live_view` | Debug viewer (overlay of the last detection) |
| | `calibrate_camera`, `capture_calibration`, `measure_baseline`, `replay_triangulation` | Offline tools: intrinsics, baseline between the two camera poses, and replay of saved shots |
| | `config/triangulation.yaml`, `config/camera_intrinsics.yaml` | All detector/alignment/geometry parameters |
| | `test/` | Unit tests for geometry, alignment, detector, calibration and baseline |

**Scripts (`scripts/`)**

- `tlaloc_nav.sh`: one command that starts everything in the right order. It waits for Nav2 and
  NTP, runs the arm homing, starts the camera and arms the base only when the arm is in its working
  pose.
- `atajos_tlaloc.sh`: shell shortcuts (`rutina ciclo`, `rutina detener`, ...).

### 1.6 Hardware

| Component | Role |
|---|---|
| Mecanum AMR (4 mecanum wheels, RoboClaw drivers, Omron encoders, MPU6500 IMU, 6S LiPo, e-stop) with the NXP S32K344 base board (Tlaloc) | Mobile base. Our firmware (`firmware/s32k344_tlaloc`) publishes and subscribes over MQTT on the robot's internal Ethernet network. |
| Intel NUC (Core i3-7100U, 2 cores / 4 threads, 7.6 GB RAM, Ubuntu 24.04) | Runs **all** the ROS 2 nodes. There is no external computer in the loop. |
| RPLidar A1 (`/dev/ttyUSB0`) | 2D scans for SLAM, AMCL, costmaps and table docking |
| 4-DOF cobot with gripper, 4 SteadyWin GIM8108-48 motors on CAN, NXP S32K312MINI-EVB board, Hall sensors | Manipulation. Our firmware (`firmware/s32k312_cobot`) runs the kinematics, collision checks, homing and gravity compensation. |
| Logitech Brio 100 USB camera on the arm | Part detection |
| PC with FactoryTalk Optix + Mosquitto broker | Cell HMI (other team) |

**Embedded firmware (in this submission).** Both microcontroller projects are included under `firmware/`:

- `firmware/s32k344_tlaloc/`: Tlaloc base firmware for the NXP S32K344, version v32 (Ethernet/lwIP, MQTT client, Omron encoders every 20 ms, MPU6500 IMU, battery, e-stop, mecanum kinematics and RoboClaw output for `tlaloc/cmd_vel`).
- `firmware/s32k312_cobot/`: arm firmware for the NXP S32K312MINI-EVB (CAN motor drivers, UART command parser with `$...*HH` frames, kinematics, collision checks and Hall-sensor homing). This is the controller that `brazo_nxp` talks to over USB serial at 460800 baud.

Both are NXP S32 Design Studio projects. Each folder has its own `README.md` that lists, file by file, what the team wrote (`src/`) and what is vendor or generated code (NXP RTD drivers, Config Tools output in `board/` and `generate/`, and the lwIP stack). Compiled output (`Debug_*`) and backup files were removed. To build, import the folder in S32 Design Studio and run Clean + Build on the `Debug_FLASH` target. The bring-up logs from the first motor tests are kept in `firmware/s32k312_cobot/bringup_tests/` as test evidence.

**MQTT credential in the S32K344 firmware.** `firmware/s32k344_tlaloc/src/tlaloc_network_config.h` defines `TLALOC_MQTT_PASS` as the placeholder `CAMBIAR_ANTES_DE_COMPILAR`. Set it to the broker password for user `tlaloc` before building. We did not publish the real value in the repository.

---

## 2. System architecture and why

### 2.1 Data flow

```mermaid
flowchart LR
  subgraph FW["Tlaloc firmware (MCU)"]
    ENC[encoders] ---|MQTT tlaloc/encoders| X1(( ))
    IMU[IMU] ---|MQTT tlaloc/imu| X2(( ))
    ST[status / e-stop / battery] ---|MQTT tlaloc/status| X3(( ))
    MOT[motor drivers]
  end

  subgraph NUC["Intel NUC - ROS 2 Jazzy (ROS_DOMAIN_ID=37)"]
    EB[encoder_bridge] --> WM[wheel_monitor] --> MO[mecanum_odometry]
    IB[imu_bridge]
    SB[status_bridge] --> BM[battery_monitor]
    MO -->|/tlaloc/wheel/odom_raw| EKF[ekf_filter_node]
    IB -->|/imu/data_raw| EKF
    EKF -->|/odom + TF odom-base_link| LS[localization_supervisor]
    LIDAR[rplidar] -->|/scan_crudo| FC[filtro_cuerpo] -->|/scan| AMCL[amcl]
    FC -->|/scan| NAV[Nav2: planner + MPPI + smoother]
    FC -->|/scan| AJ[ajuste_mesa]
    AMCL -->|TF map-odom| NAV
    NAV -->|/cmd_vel_nav| GATE[motion_safety_gate]
    AJ -->|/cmd_vel_nav| GATE
    RUT[rutina] -->|/cmd_vel_nav lateral centering| GATE
    LS -->|/tlaloc/localization_valid| GATE
    SB -->|/tlaloc/estop| GATE
    GATE -->|/tlaloc/cmd_vel_safe| CVB[cmd_vel_bridge]
    CAM[camera_node] -->|/camera/image_raw sensor QoS| TRI[triangulation_node]
    CAM --> REP[image_transport republish] -->|compressed| VIEW[live_view / remote]
    TRI -->|/triangulation/result_json| RUT
    RUT -->|NavigateToPose action| NAV
    RUT -->|Trigger services| AJ
    RUT -->|Trigger services| TRI
    RUT -->|/cobot/cmd + Trigger| BR[brazo_nxp]
    BR -->|/cobot/estado, /cobot/respuesta, /cobot/joint_states| RUT
    BR --> UJ[union_joint_states] -->|/joint_states| RSP[robot_state_publisher]
    WM --> UJ
    RUT -->|/rutina/estado, /rutina/evento| OB[optix_bridge]
  end

  X1 --> EB
  X2 --> IB
  X3 --> SB
  CVB -->|MQTT tlaloc/cmd_vel| MOT
  BR <-->|USB serial, $cmd*HH| NXP[NXP S32K312 arm controller]
  OB <-->|MQTT amr/comando, amr/estado, amr/pieza_entregada| OPTIX[FactoryTalk Optix HMI]
```

**There is exactly one path to the motors:** `/cmd_vel_nav` → `motion_safety_gate` →
`/tlaloc/cmd_vel_safe` → `cmd_vel_bridge` → MQTT. Nav2, the docking node, the lateral centering in
the routine and the keyboard teleop all publish to the same input. None of them can bypass the
e-stop or the localization check, and the docking node, the routine and teleop are documented as
"never use while another one is driving".

### 2.2 Routine sequence (closed loop)

```mermaid
sequenceDiagram
  participant R as rutina
  participant N as Nav2
  participant A as ajuste_mesa (LiDAR)
  participant T as triangulation_node
  participant B as brazo_nxp / NXP
  participant O as optix_bridge
  R->>N: NavigateToPose(RECOGER)
  N-->>R: succeeded (AMCL ~5-8 cm error)
  R->>A: /tlaloc/ajuste_mesa/ajustar_recoger
  A-->>R: dist 0.435 m (target 0.434), angle -0.36 deg
  R->>B: pose A (camera looking at the table)
  R->>T: capture shot 1, template match vs background
  Note over R: if |du - du_ref| > 8 px, strafe sideways (odometry), re-dock
  R->>B: pose B
  R->>T: capture shot 2, 3D point
  R->>R: correction = point - reference, rotated to arm frame
  R->>B: grasp at taught pose + correction, close gripper, lift
  R->>B: pose A again
  R->>T: is the part still on the table?
  alt still there
    R->>R: retry (max 3)
  else table empty
    R->>N: back up 25 cm, NavigateToPose(UR3)
    R->>A: ajustar_ur3
    R->>B: drop sequence, back to transport pose
    R->>O: /rutina/evento PIEZA_ENTREGADA
    O-->>O: MQTT amr/pieza_entregada
    R->>N: back up, NavigateToPose(INICIO)
  end
```

While the arm moves, the base is **disarmed**, so the two can never move at the same time.

### 2.3 ROS 2 computation graph

**Topics**

| Topic | Type | Publisher → Subscriber(s) | QoS |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` 1280×720 bgr8 | camera_node → triangulation_node, republisher | `sensor_data` (best effort, depth 5) |
| `/camera/image_transport/compressed` | `CompressedImage` | republisher → live_view / remote viewers | default |
| `/scan_crudo` | `LaserScan` | rplidar → filtro_cuerpo | `sensor_data` |
| `/scan` | `LaserScan` | filtro_cuerpo → AMCL, costmaps, ajuste_mesa | reliable, depth 10 (ajuste_mesa subscribes with `sensor_data`) |
| `/tlaloc/encoder_samples` | `JointState` | encoder_bridge → wheel_monitor | reliable, 10 |
| `/tlaloc/joint_states` | `JointState` | wheel_monitor → mecanum_odometry, union_joint_states, imu_bridge | reliable, 10 |
| `/tlaloc/wheel/odom_raw` | `nav_msgs/Odometry` | mecanum_odometry → EKF, rutina, ajuste_mesa | reliable, 10 |
| `/imu/data_raw` | `sensor_msgs/Imu` | imu_bridge → EKF | reliable, 10 |
| `/odom` | `Odometry` (30 Hz) | EKF → Nav2, supervisor, optix_bridge | reliable, 10 |
| `/tlaloc/localization_valid` | `Bool` | localization_supervisor → gate, optix_bridge | reliable, 10 |
| `/tlaloc/estop` | `Bool` | status_bridge → gate, brazo_nxp, optix_bridge | reliable, 10 |
| `/cmd_vel_nav` | `Twist` | velocity_smoother, ajuste_mesa, rutina, teleop → gate | reliable, 10 |
| `/tlaloc/cmd_vel_safe` | `Twist` | gate → cmd_vel_bridge | reliable, 10 |
| `/tlaloc/motion_state`, `/tlaloc/motion_enabled` | `String`, `Bool` | gate → ajuste_mesa, rutina, optix_bridge | reliable, 10 |
| `/tlaloc/battery`, `/tlaloc/battery_level` | `BatteryState`, `String` | battery_monitor → optix_bridge | reliable, 10 |
| `/cobot/joint_states` | `JointState` | brazo_nxp → union_joint_states, rutina | reliable, 10 |
| `/cobot/estado`, `/cobot/respuesta` | `String` | brazo_nxp → rutina | reliable, 10 |
| `/cobot/cmd` | `String` | rutina → brazo_nxp | reliable, 10 |
| `/joint_states` | `JointState` | union_joint_states → robot_state_publisher | reliable, 20 |
| `/triangulation/object_position` | `geometry_msgs/PointStamped` | triangulation_node → (RViz) | reliable, 10 |
| `/triangulation/result_json` | `String` (JSON) | triangulation_node → rutina | reliable, 10 |
| `/rutina/estado` | `String` (JSON, 2 Hz) | rutina → optix_bridge | reliable, 10 |
| `/rutina/evento` | `String` | rutina → optix_bridge (`PIEZA_ENTREGADA`) | reliable, 10 |

**Services** (all `std_srvs/Trigger`; each one blocks until the action finishes and answers OK or the
reason it failed)

- `/rutina/ciclo`, `/rutina/detener`, `/rutina/ir_recoger`, `/rutina/recoger`, `/rutina/ir_ur3`,
  `/rutina/dejar`, `/rutina/ir_inicio`, `/rutina/fotos`, `/rutina/calibrar_fondos`,
  `/rutina/calibrar_referencia`
- `/tlaloc/ajuste_mesa/{medir, ajustar, ajustar_recoger, ajustar_ur3, retroceder}`
- `/triangulation/{capture, reset, capture_background, capture_background_2, debug_snapshot}`
- `/cobot/{inicializar, homing, trabajo, pinza_abrir, pinza_cerrar, detener, rearmar}`
- `/tlaloc/arm_motion`, `/tlaloc/disarm_motion`
- `/request_nomotion_update` (`std_srvs/Empty`, AMCL): called while the robot is parked, so AMCL
  refines its pose before docking.

**Actions:** `navigate_to_pose` (`nav2_msgs/NavigateToPose`) from `rutina` and `optix_bridge`.

**Custom messages:** we did not define `.msg`/`.srv` files. Services are plain `Trigger`, and the
richer data (triangulation result, routine state) goes as JSON in `std_msgs/String`. This was a
deliberate choice: `rutina`, `optix_bridge` and the Optix side kept changing fields during
integration, and JSON let us add a field without rebuilding interfaces on both workspaces. The cost
is that the type is not checked. We validate the fields when parsing.

**MQTT topics** (outside ROS)

| Topic | Direction | Rate / QoS | Content |
|---|---|---|---|
| `tlaloc/encoders` | MCU → NUC | every 20 ms, QoS 0 | wheel counts + `uptime_ms` + firmware `boot_id` |
| `tlaloc/imu` | MCU → NUC | polled every 100 ms, QoS 0 | accel/gyro |
| `tlaloc/status` | MCU → NUC | 1 Hz, QoS 0 | online, motors_enabled, e-stop, `batt_mV` |
| `tlaloc/cmd_vel` | NUC → MCU | 20 Hz, QoS 0 | `vx, vy, wz, seq, valid_ms=300` |
| `amr/comando` | Optix → NUC | on demand, QoS 1 | `Comando` = INICIAR, DETENER, ARMAR, IR_A, PIEZA_LISTA, MESA_LIBRE, ESTADO |
| `amr/estado` | NUC → Optix | 2 Hz, QoS 1, retained | Conectado, Modo, Paro, LocalizacionOK, Bateria, Rutina, Paso, Ciclos, Respuesta, X, Y, Yaw |
| `amr/pieza_entregada` | NUC → Optix | event, QoS 1 | `PiezaEntregada` (cycle number) |

Both directions with Optix use the Optix JSON format
`{"Timestamp": ..., "Records": [{"TagName": ..., "Value": ...}]}`.

### 2.4 TF2 tree

```
map
 └── odom                      (AMCL)
      └── base_link            (EKF, robot_localization, 30 Hz)
           ├── chassis_link ── piso_medio_link ── segundo_piso_link     (static, URDF)
           ├── front/rear_left/right_wheel_link                          (wheel joints, /tlaloc/joint_states)
           ├── imu_link                                                  (static)
           ├── laser                                                     (static, yaw 90°)
           └── cobot_pedestal ── cobot_base ── cobot_link1..4 ── cobot_tcp
                                                     └── camera_link ── camera_optical_frame
                                                        (arm joints from /cobot/joint_states)
```

Only the EKF publishes `odom → base_link`. The odometry node publishes the message but not the TF,
so two nodes never publish the same transform.

### 2.5 Why we split things this way

- **Everything runs on the NUC.** The robot has to work in the lab and in the presentation room,
  where the Wi-Fi is not ours and drops often (our SSH sessions dropped several times on 3-Dec).
  Wi-Fi is used only for SSH and the Optix link, and neither one is needed for the robot to finish a
  cycle once it has started.
- **Hard real-time stays on the microcontrollers.** Motor PID, encoder sampling and the e-stop live
  on the Tlaloc MCU, and joint control, inverse kinematics, collision checks and Hall-sensor homing
  live on the NXP. The NUC sends goals and supervises. Moving the arm kinematics from Python to the
  NXP (§3.5) is the change that made the arm reliable.
- **The camera is not streamed raw over the network.** Raw 1280×720 bgr8 at 30 FPS is about
  83 MB/s, so it stays inside the NUC (zero-copy is not available in rclpy, but at least it never
  touches Wi-Fi). For remote debugging we use the compressed `image_transport` topic. The
  triangulation node does not process every frame. It only grabs the newest frame when its
  `capture` service is called, and rejects frames older than 150 ms (`max_frame_age_s`). This keeps
  the CPU free for Nav2.
- **Services for steps, topics for state.** Every routine step is a blocking `Trigger` service that
  answers with a human-readable reason. A failed step can stop the cycle with a clear message, for
  example `"recoger DETENIDA: la pieza sigue en la mesa"`. State and events (`/rutina/estado`,
  `/rutina/evento`) are topics, so the Optix bridge can listen without being in the control path.
- **One `MultiThreadedExecutor` + `ReentrantCallbackGroup` in `rutina`.** The routine waits on Nav2
  actions, services and topic callbacks at the same time. Inside a service callback it has to wait
  for other callbacks (Nav2 result, arm answer, camera JSON), which a single-threaded executor cannot
  run while it is blocked. It uses 8 threads, and a `threading.Lock` makes sure only one routine task
  runs at a time.

---

## 3. Justification of implementations (with measurements)

All numbers come from our logs on 2–3 Dec 2026 (`~/logs/nav_*.log` on the NUC) or from benchmarks
we ran on the NUC itself. `tools/bench_vision.py` is included.

### 3.1 Cycle timing (real runs)

| Step | Measured duration | Notes |
|---|---|---|
| `ir_recoger` (INICIO → RECOGER + docking) | 23–25 s (65–87 s in runs where Nav2 had to replan around chairs) | 1.4 m path |
| `recoger` (centering, 2 photos, grasp, lift, verification) | 74–75 s typical; 109 s with centering + verification | 385 s in one run that needed 3 grasp attempts |
| `ir_ur3` (back up + ~9 m path + docking) | 66–97 s | |
| `dejar` | 57–58 s | |
| `ir_inicio` | 69 s | |
| **Full `ciclo`** | **568 s (~9.5 min)** for the complete run logged on 3-Dec | Arm motion dominates, because it runs slowly on purpose near the tables |

The arm motion, not the computation, is the bottleneck. We kept the arm slow on purpose (fine
profile 12/25 near the table) because the table is not in the NXP collision model.

### 3.2 Navigation: MPPI Omni and CPU budget

- **Why MPPI instead of DWB or Regulated Pure Pursuit:** our base is mecanum, and we wanted Nav2 to
  use the sideways motion when approaching a table. Regulated Pure Pursuit only drives
  differential-style. DWB can do holonomic motion but needs separate tuning of many critics, while
  MPPI with `motion_model: Omni` samples `vx, vy, wz` directly and is the Nav2 recommendation for
  holonomic bases.
- **The cost of MPPI on an i3-7100U.** With the Nav2 example settings (20 Hz, `time_steps` 56,
  `batch_size` 2000) the controller only reached **6–12 Hz** and Nav2 warned on every cycle. We
  changed to **10 Hz, 30 steps × 0.1 s (same 3 s horizon), batch 1000**. With these settings the
  "missed its desired rate" warning showed up 27 times during all of 3-Dec (dips to 5.4–7.2 Hz, and
  one to 2 Hz while the camera alignment and AMCL were both running). That is a minor latency issue
  that we accept: at 0.25 m/s, 7 Hz still means one command every 3.5 cm.
- **AMCL:** 500–1000 particles (instead of 2000) to save CPU, the omni motion model, and an update
  every 10 cm or 0.10 rad. Its error at the goal was 5–8 cm, too large for the gripper, which is why
  `ajuste_mesa` exists (§3.3).
- **Global planner:** NavFn with A\* and `allow_unknown: false`. The map is small (241×223 cells at
  5 cm), so planning takes almost no time. Smac would not give us anything for a 2D omni robot in
  a room this size.
- **Inflation radius history:** 0.55 m (29-Nov) → 0.45 (1-Dec) → 0.35 → **0.40 m** (3-Dec, because
  at 0.35 it got too close to a wall), with `cost_scaling_factor` 4.0. These are field-tuned
  values, not theory.

### 3.3 Table docking with the LiDAR instead of only Nav2

Nav2 stops within the goal tolerance (10 cm, 9°). The gripper needs about ±1 cm. `ajuste_mesa` fits
a line `x = a + b·y` to the scan points in a window in front of the robot (the table front has a
cardboard skirt at LiDAR height). It drives the robot slowly until the distance and angle are right.

Results from the logs:

| Table | Target | Achieved (all logged runs) | Angle |
|---|---|---|---|
| RECOGER | 0.434 m | 0.435, 0.435, 0.435, 0.436, 0.437 m | −0.07° to −0.47° |
| UR3 | 0.382 m | 0.381, 0.383, 0.384, 0.385 m | −0.05° to −0.47° |

That is **≤ 3 mm and < 0.5°**, about 20 times better than AMCL alone. The lateral error is not
corrected here. The camera handles it (§3.4).

**Friction problem:** with very small corrections the mecanum wheels did not move at all, because
the command was below the static friction. We added a "push" rule: if the robot does not progress
1 mm or 0.1° in 0.8 s, the minimum speed is multiplied up to 2.5×. The same rule is used in the
lateral centering.

### 3.4 Vision: two-shot triangulation with background subtraction

**Why not a neural network / OpenVINO?** In HW03 we ran MobileNet-SSD with OpenVINO on the Neural
Compute Stick. For this part it was the wrong tool:

- The part is a **plain grey aluminium prism on a shiny wooden table**. It is not a COCO class, and a
  bounding box is not precise enough. We need its center to about 1 mm, not "there is an object
  here".
- Retraining needs a labeled dataset we did not have time to build.

The scene is fixed (same table, the robot docks to ±3 mm), so **background subtraction against a
stored photo of the empty table** is very reliable, and it is cheap. For the depth we did not have
a stereo camera, so we use **the same camera from two arm poses** (A and B). The baseline between
them was measured with a checkerboard: `[0.0024, −0.0890, −0.0444] m`, RMS 0.38 mm. The 3D point is
the midpoint of the two rays.

**Pipeline per shot:**

1. **Alignment (ECC, sub-pixel translation)** against the background of the same pose. The robot
   never parks identically, and the arm returns to pose A with ~0.5° of pitch difference. That
   shifts the image by up to 13 px vertically, enough to ruin the subtraction. The top of the image
   (far wall), the ROI borders and the bottom 70 px (the gripper) are excluded, so only the table is
   used to align.
2. **Background subtraction** with an Otsu threshold (floor 15).
3. **Blob selection on an opened mask (`separar_ksize` 15),** so the thin tape lines touching the
   part are not merged with it.
4. **Centroid of the top plate** (`plate_quad`), not of the whole blob, because the stem below the
   plate shifts the blob centroid.
5. **Triangulation**, with these quality gates: ray gap, parallax, and an **epipolar error ≤ 16 px**.

**Measured on the NUC** (`tools/bench_vision.py`, 18 real shots from 3-Dec, 1280×720):

| Configuration | Mean time per shot | p95 | Result |
|---|---|---|---|
| Alignment + detection, `separar_ksize` 15 (**used**) | **474 ms** (shot A), 436 ms (shot B) | 530 ms | 0 wrong detections. The 2 empty-table verification shots correctly report "not found". |
| Alignment + detection, `separar_ksize` 0 (before 3-Dec) | 594 ms | 1612 ms | **3 shots picked the tape instead of the part** (e.g. (629, 464) instead of (684, 227)), and **2 false positives** on the empty table |
| Detection only, no alignment | 29 ms | 49 ms | Fast, but wrong whenever the robot parks off to one side |

So about 95% of the vision time is the ECC alignment. We kept it because without it the error was
around 20 mm, and half a second per photo is nothing compared with the arm motion (~10 s per photo
pose). The `separar_ksize` change was the one that fixed "it picked the tape", which happened during
our tests on 3-Dec. It also made the grasp verification trustworthy, because before it the empty
table sometimes looked like it still had a part.

**Triangulation quality** (33 triangulations logged on 2–3 Dec):

- Ray gap (how close the two rays pass): median **1.4 mm**, max 6.6 mm
- Epipolar error: median **2.9 px**, max 12.6 px. We raised the limit from 6 to 16 px because a
  perfectly good reference shot was rejected at 6.56 px.
- Parallax between A and B: 6.5–8.0°
- **Repeatability:** reference at 13:43 = (29.5, −51.0, 618.2) mm. The next run, without touching
  the part, measured (29.7, −51.0, 619.3) mm, and the grasp correction was **+0.9 / +0.2 mm**.

**Lateral centering:** if shot A says the robot parked more than 8 px (~3 mm) off its reference, the
robot strafes using wheel odometry (0.00025 m/px, max 5 cm per move, 12 cm total) and docks again.
We measure the offset with template matching on a strip of the table (score 0.98) rather than ECC,
because ECC failed (cc = 0) when the offset was large.

**Grasp verification:** after lifting, the arm goes back to pose A and takes one more photo. If a
blob appears within 80 px of where the part was, the grasp failed and the robot retries. In the
logs, one run succeeded on the **3rd attempt** thanks to this. Without it, the robot would have
driven to the UR3 with an empty gripper.

### 3.5 Arm interface: moving kinematics to the NXP

Our first bridge (`tlaloc_cobot/cobot_bridge`) was a Python translation of our MATLAB model
(`Cobot_4GDL_CLIK_Gemelo.m`). The NUC computed the inverse kinematics and collision checks and sent
the moves to the S32K312 over UART. It also had to send a watchdog byte every 200 ms, or the arm
stopped. That made the arm depend on the NUC's timing, and the NUC is also running Nav2, AMCL and
the camera.

The final firmware does the IK, the collision check, gravity compensation and Hall-sensor homing on
the S32K312. `brazo_nxp` sends short text commands with a checksum (`$comando*HH`) and waits for the
answer. A whole move is a single message, so NUC load no longer affects how the arm moves. Two more
safety rules came out of testing:

- The arm only publishes `/cobot/joint_states` after homing. Before homing the angles mean
  nothing, and we don't want RViz or the routine to believe them.
- The arm joints are published on `/cobot/joint_states`, never on `/tlaloc/joint_states`. When we
  mixed them, the odometry received a message with no wheel velocities, invalidated itself, and the
  safety gate blocked the robot ("Velocidades incompletas", 29-Nov).

### 3.6 Tlaloc interface: MQTT QoS 0 + sequence + validity window

The firmware speaks MQTT. For velocity commands we use **QoS 0 at 20 Hz**, plus a sequence number
and `valid_ms = 300`, so the firmware can discard anything stale or out of order. With QoS 1 a reconnect can
re-deliver old messages late, and an old velocity command is worse than a lost one. If ROS stops
publishing, the bridge keeps sending zeros. Command limits are also enforced in the bridge
(0.4 m/s, 0.7 rad/s) in addition to the gate.

The **safety gate is fail-closed:** it starts BLOCKED, it never re-arms by itself after a fault, and
"e-stop field missing" or "no status for 3 s" is treated as e-stop **pressed**. To arm it you need
the service call **and** then a zero command, so a stale non-zero command cannot start the motors.

For Optix we used **QoS 1** with a retained state message and a last will (`Conectado: false`).
Those messages are low-rate state, where delivery matters more than freshness.

### 3.7 State estimation: EKF with wheel velocities + IMU yaw rate

The EKF fuses only `vx, vy` from the wheels and `vyaw` from the MPU6500 gyro (2D mode, 30 Hz). The
MPU6500 has no magnetometer, so there is no absolute heading to fuse. Mecanum wheels slip more when
rotating than when translating, so the yaw rate comes from the gyro and not from the wheels. We
measured a gyro z bias of about −0.001 rad/s (about 4° per minute of fake rotation with the robot
still), so `imu_bridge` re-estimates the bias every time the wheels have been stopped for 0.5 s.

### 3.8 Base bench tests (firmware, MQTT link, EKF)

Measured on 24-Nov with the robot lifted and no load. Method, raw data and scripts are in
[`pruebas/`](pruebas/) (`RESULTADOS.md` explains each test).

| Test | Result |
|---|---|
| Command → motors active (n=20) | 97 ± 20 ms (55–145) |
| Stop after zero command (n=10) | 0.27 ± 0.03 s |
| Stop after commands stop arriving (n=10) | 0.50 ± 0.02 s |
| E-stop (n=5) | 0.11 ± 0.03 s |
| Wheel speed error at 0.10–0.20 m/s | 1.3 % mean, 3.5 % max |
| Wheel speed error at 0.05 m/s | 3.4 % mean, 8.1 % max |
| Encoders at 50 Hz for 10 min | 29 866 messages (99.6 %) |
| IMU at 10 Hz for 10 min | 5974 messages (99.6 %) |
| Ping NUC–board (3000) | no loss, 2.7 ms mean RTT |
| EKF heading drift at rest, 10 min | 0.95° |

| Latency and stops | Error per wheel | Board reset while localizing |
|---|---|---|
| ![](pruebas/graficas/fig_banco_tiempos.png) | ![](pruebas/graficas/fig_seguimiento.png) | ![](pruebas/graficas/fig_reinicio_ekf.png) |

The reset test is why the gate checks the age of the wheel and IMU data and not only the EKF output:
during the 22.8 s outage the EKF kept publishing and extrapolating, while the supervisor declared the
pose invalid 0.6 s after the last message and the base stayed blocked.

### 3.9 Electronics

The full wiring is documented in [`electronica/`](electronica/). In short: LiPo 6S → 40 A fuse →
anti-spark → distribution block → two RoboClaw drivers (addresses 128 and 129), NUC converter (5 A),
24→5 V regulator for the Omron encoders (2 A), battery divider to the ADC (1 A) and the arm at 24 V (2 A).
The e-stop has two contacts: NO to the RoboClaw S3 input (hardware stop of the motors) and NC to PTE23
on the S32K344 (read with 20 ms debounce and published in `tlaloc/status`). The ADC battery reading
is not valid yet (missing bottom resistor or ground of the divider), so firmware v32 falls back to the
RoboClaw voltage and reports the source in `batt_src`.

---

## 4. How it works and how to run it

### 4.1 Execution flow (from sensor to actuation)

1. **Sensors in:** the Tlaloc MCU publishes encoders, IMU and status over MQTT. Our bridges turn
   them into ROS messages. The RPLidar publishes `/scan_crudo`, and `filtro_cuerpo` removes the
   points that hit our own arm.
2. **State estimation:** `mecanum_odometry` + IMU go into the EKF (`odom → base_link`). AMCL matches
   `/scan` against the map (`map → odom`). `localization_supervisor` says whether all of this is
   fresh.
3. **Planning:** `rutina` sends `NavigateToPose` to the zone in `zonas.yaml`. NavFn plans and MPPI
   computes `vx, vy, wz` at 10 Hz. Those go through `velocity_smoother` → `/cmd_vel_nav`.
4. **Safety:** `motion_safety_gate` forwards the command only if the robot is armed, localized and
   the e-stop is released → `cmd_vel_bridge` → MQTT → motors.
5. **Docking:** `ajuste_mesa` fits the table line from `/scan` and finishes the approach.
6. **Perception:** `rutina` moves the arm to pose A and calls `/triangulation/capture`. If needed
   it strafes and docks again. Then it moves to pose B and captures again. `triangulation_node`
   aligns, subtracts the background, finds the part and triangulates (JSON on
   `/triangulation/result_json`).
7. **Decision:** `rutina` turns the 3D point into a correction in the arm frame (difference from
   the reference, rotated by the camera pitch and a measured 9.7° yaw offset) and checks it against
   the limits.
8. **Actuation:** `rutina` sends the grasp sequence to `brazo_nxp` (the NXP does IK and collision
   checks), closes the gripper and lifts. Then it verifies with the camera, retrying if needed.
9. **Delivery:** Nav2 to the UR3 → docking → drop → `/rutina/evento PIEZA_ENTREGADA` →
   `optix_bridge` → MQTT `amr/pieza_entregada` → Nav2 to INICIO.

### 4.2 Setup (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-mppi-controller ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
  ros-jazzy-rplidar-ros ros-jazzy-image-transport-plugins ros-jazzy-cv-bridge \
  python3-paho-mqtt python3-opencv python3-numpy python3-yaml python3-serial \
  python3-colcon-common-extensions tmux
```

Copy the two workspaces to the home folder exactly as in this archive. The scripts expect
`~/tlaloc_ws` and `~/hw03_ws`.

```bash
cp -r tlaloc_ws hw03_ws ~/
mkdir -p ~/mapas ~/logs
cp maps/* ~/mapas/
cp scripts/tlaloc_nav.sh scripts/atajos_tlaloc.sh ~/ && chmod +x ~/tlaloc_nav.sh
echo 'source ~/atajos_tlaloc.sh' >> ~/.bashrc
```

**MQTT credentials (not included on purpose).** Create `~/.config/tlaloc/mqtt.env` with
permissions 600:

```
TLALOC_MQTT_USER=<user of the Tlaloc broker>
TLALOC_MQTT_PASS=<password>
```

For Optix, create `~/.config/tlaloc/optix.env` (`OPTIX_MQTT_HOST`, `OPTIX_MQTT_PORT`,
`OPTIX_MQTT_USER`, `OPTIX_MQTT_PASS`; another path can be given in `OPTIX_MQTT_CRED`). Without credentials the bridges refuse to start
(fail-closed), and without `status_bridge` the gate stays blocked.

### 4.3 Build

```bash
source /opt/ros/jazzy/setup.bash
cd ~/tlaloc_ws && colcon build --symlink-install
cd ~/hw03_ws  && colcon build --symlink-install
```

Firmware is built separately with NXP S32 Design Studio, not with `colcon` (see §1.6).

Optional unit tests for the vision math:

```bash
cd ~/hw03_ws && colcon test --packages-select hw_triangulation && colcon test-result --verbose
```

### 4.4 One-time calibration (only if the map, camera or lighting changes)

| What | How |
|---|---|
| Map | `ros2 launch tlaloc_navegacion mapeo.launch.py` + `ros2 run tlaloc_navegacion teleop_tlaloc`, then `ros2 run nav2_map_server map_saver_cli -f ~/mapas/celda_v1` (start at INICIO, which becomes (0, 0)) |
| Zones | Drive to each spot and copy the AMCL pose into `~/mapas/zonas.yaml` |
| Camera intrinsics | `ros2 run hw_triangulation capture_calibration` + `calibrate_camera` (checkerboard) |
| Baseline A→B | `ros2 run hw_triangulation measure_baseline` |
| Backgrounds | Robot at RECOGER, table **empty**: `rutina calibrar_fondos` |
| Reference | Part on its cross: `rutina calibrar_referencia` (the taught grasp is saved with it in `~/mapas/rutina_calib.yaml`) |

### 4.5 Run the demo

Put the robot at INICIO with the e-stop released, the part on the cross at RECOGER, and the UR3
table free.

```bash
ssh <user>@<nuc-ip>
tmux new-session -d -s tlaloc "bash -lc \"~/tlaloc_nav.sh optix; exec bash\""
tmux attach -t tlaloc        # wait for: [OK] ARMADO   (detach: Ctrl+b, d)
```

`tlaloc_nav.sh` starts the navigation launch and waits for Nav2 to become active. It then starts the
arm node, runs pinza → homing → working pose, starts the camera and triangulation, and arms the base
only if the arm reached its working pose.

**Start one cycle from the terminal:**

```bash
rutina ciclo                 # = ros2 service call /rutina/ciclo std_srvs/srv/Trigger
rutina detener               # from another terminal, stops everything
```

**Or from Optix:** publish `Comando = "INICIAR"` on `amr/comando`. For the next cycles, send
`PIEZA_LISTA` and `MESA_LIBRE`; the robot starts again when it has received both. `DETENER` stops it.

**Individual steps** (useful for debugging): `rutina ir_recoger`, `rutina recoger`, `rutina ir_ur3`,
`rutina dejar`, `rutina ir_inicio`.

**After the physical e-stop:**

```bash
ros2 service call /cobot/rearmar std_srvs/srv/Trigger
~/tlaloc_nav.sh armar
```

**Visualize (optional, from a laptop on the same network and `ROS_DOMAIN_ID=37`):** `rviz2` with
the `map` fixed frame shows the map, `/scan`, the Nav2 plan and the robot model with the real arm
joints. `ros2 run hw_triangulation live_view` shows the camera with the last detection.

---

## 5. Known limitations and what we would do next

- **Color detection.** The Brio is an RGB camera, and a teammate is testing an HSV mask for the part.
  Combining it with background subtraction (AND of both masks) should make the detector immune to
  people or chairs in the background. It is not merged yet, because we only want to change the
  detector after replaying it on all saved shots (`replay_triangulation`).
- **Speed.** About 9.5 min per cycle. The arm could go faster in free space. The real fix would be
  adding the table to the NXP collision model so the fine (slow) profile is used less.
- **Nav2 CPU.** On a better CPU (or with the camera alignment moved to an Intel iGPU via OpenCV
  T-API) the controller could run at 20 Hz again.
- **Re-localization** after someone pushes the robot is manual. A small "go to INICIO and publish
  /initialpose" helper in Optix would remove that step.
- **Calibration is per site.** The backgrounds and reference grasp are tied to one table and one
  lighting setup.

---

## 6. Repository layout

```
Team_3_Final_Project/
├── README.md                      <- this file
├── demo_30s.mp4                   <- demo video
├── tlaloc_ws/src/
│   ├── tlaloc_bringup/            launch (sensors, localization, motion, description), URDF
│   ├── tlaloc_mqtt_bridge/        MQTT <-> ROS 2 bridges for the Tlaloc firmware
│   ├── tlaloc_odometry/           mecanum odometry, EKF config, supervisor, safety gate
│   ├── tlaloc_navegacion/         rutina, ajuste_mesa, brazo_nxp, optix_bridge, Nav2/SLAM config, launch
│   └── tlaloc_cobot/              legacy arm bridge (not launched, see 1.5)
├── hw03_ws/src/
│   ├── hw03_camera/               camera node + compressed republisher
│   └── hw_triangulation/          detector, alignment, geometry, node, calibration tools, tests
├── maps/                          celda_v1 map, zonas.yaml, slam config, rutina_calib.yaml
├── scripts/                       tlaloc_nav.sh, atajos_tlaloc.sh
├── firmware/s32k344_tlaloc/       Tlaloc base firmware (S32 Design Studio project, lwIP/MQTT), own README
├── firmware/s32k312_cobot/        cobot arm firmware (S32 Design Studio project, CAN motors, UART protocol), own README
│   └── bringup_tests/             logs and notes from the first motor bring-up (test evidence)
├── tools/bench_vision.py          benchmark used in 3.4
├── tools/hw03_live_stream.py      HW03 MJPEG viewer that live_view.py is based on
├── electronica/                   power, motor drivers, sensors, e-stop, network (Spanish)
├── pruebas/                       bench, communication and EKF tests: raw data, scripts, plots
├── brazo_modelo/                  arm MATLAB/Simscape model, CAD parts, technical sheet
├── seguridad_mqtt_tls/            Mosquitto with TLS + users + ACL, install script and tests
├── vision_ml/                     earlier person detector (MobileNet-SSD + OpenVINO)
├── reporte/                       final IEEE report (PDF, LaTeX source and figures)
└── docs/                          photos, map, annotated shots A/B, example result;
                                   AMR_CADFinal/ = final SolidWorks CAD of the base (open AMR.SLDASM)
                                   Brazo_CAD/ = SolidWorks CAD of the arm and gripper (Final_assembly.SLDASM)
```

No `build/`, `install/`, `log/` or `Debug_*` build output, no bags, and no real credentials are included (the MQTT password is a placeholder, see §1.6). The final system does not use a
neural network (see §3.4 for why); the earlier OpenVINO person detector is kept in `vision_ml/` for reference.

Example shots (A and B, 3-Dec, after the last calibration):

![Shot A](docs/shot_A_annotated.jpg)
![Shot B](docs/shot_B_annotated.jpg)

---

## 7. AI usage note

We used **Claude (Anthropic)** through Claude Code during the project.

- **Debugging on the robot.** We gave it SSH access to the NUC and used it to read logs, find why
  things failed and propose fixes. For example: the sign of the lateral correction, the tape being
  detected instead of the part, and the arm joints invalidating the odometry. It applied the
  changes we approved, always with a backup first. Every motion test was run and watched by us at
  the robot, with the e-stop in hand.
- **Code.** It helped write and refactor parts of `rutina.py` (grasp verification, lateral
  centering, e-stop cancellation), `ajuste_mesa.py` (friction push), the `separar_ksize` option in
  the detector, and the Optix bridge debugging.
- **Measurements and documentation.** It ran the vision benchmark on the NUC, pulled the statistics
  in §3 from our logs, and drafted this README, which we then reviewed and corrected.

What we did ourselves: the mechanical setup, the taught arm poses, the camera calibration with the
checkerboard, all the physical tests, and deciding which changes to keep. Every number in this
document comes from our own logs or from runs on our robot.

---

## 8. Team contributions

| Member | Student ID | Main responsibilities |
|---|---|---|
| Juan Pablo Angulo Díaz | A01743162 | FactoryTalk Optix HMI and its MQTT integration with the AMR (`amr/comando`, `amr/estado`, `amr/pieza_entregada`) |
| Rosalía Begoña Gutiérrez Ize | A00572570 | Navigation: SLAM map of the lab, Nav2 configuration and tuning (AMCL, MPPI Omni, costmaps), table docking with the LiDAR (`ajuste_mesa`). Tlaloc base firmware for the NXP S32K344 (`firmware/s32k344_tlaloc`) and its ROS 2 interface: MQTT bridges, mecanum odometry, EKF and safety gate. AMR electronics (power distribution, RoboClaw setup, encoders, IMU, e-stop wiring, battery measurement; see `electronica/`). Bench, communication and EKF tests (`pruebas/`). Integration of the full routine (`rutina`, `tlaloc_nav.sh`) and field testing |
| Jorge Eduardo Lerma Álvarez | A01643511 | Mechanical design of the AMR |
| Héctor Manuel Salazar Franco | A00573226 | Cobot: mechanical design of the arm and its control (NXP S32K312 firmware: kinematics, homing, gripper) |
| Adriana Lizeth González Jiménez | A01645145 | Vision: camera, calibration and part detection/triangulation (`hw03_camera`, `hw_triangulation`); gripper; RGB color detection (in progress) |
