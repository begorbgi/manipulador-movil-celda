# tlaloc_navegacion

Mapeo, navegación y misión del AMR mecanum (la tarjeta S32K344 de la base se llama Tlaloc) (ROS 2 Jazzy, NUC7i5).

| Archivo | Qué es |
|---|---|
| `launch/robot.launch.py` | Base del robot: `tlaloc_bringup/motion.launch.py` + `description.launch.py` + RPLidar A1 |
| `launch/mapeo.launch.py` | Base + `slam_toolbox` (online async) |
| `launch/navegacion.launch.py` | Base + `map_server` + AMCL (Omni) + Nav2 (MPPI Omni); `optix:=true` agrega la rutina |
| `config/slam_tlaloc.yaml` | Parámetros de SLAM |
| `config/nav2_tlaloc.yaml` | Parámetros de AMCL, costmaps, MPPI, planner, behaviors, smoother |
| `config/zonas.yaml` | Plantilla de zonas (INICIO, UR3, CARGA) en el marco `map` |
| `teleop_tlaloc` | Teclado estilo TurtleBot con movimiento lateral (publica `/cmd_vel_nav` a 10 Hz) |
| `optix_bridge` | Puente MQTT con FactoryTalk Optix + rutina de la celda (Nav2 real o simulado) |
| `lidar_frente` | Ayuda para verificar la orientación del LiDAR |
| `pgm2png` | Convierte el mapa `.pgm` a `.png` |

## Cadena de velocidad

```
teleop / optix_bridge ──────────────┐
Nav2: controller/behavior ─► /nav2/cmd_vel_raw ─► velocity_smoother ─┤
                                                                      ▼
                                                                /cmd_vel_nav
                                                                      ▼
                                   motion_safety_gate (arme, paro, localización, timeouts)
                                                                      ▼
                                   /tlaloc/cmd_vel_safe ─► cmd_vel_bridge ─► MQTT ─► Tlaloc (S32K344)
```

Nada llega a los motores sin pasar por el gate. El gate arranca **BLOQUEADO**: hay que armarlo
(teleop lo hace al arrancar y con `r`; Optix con `ARMAR`/`INICIAR`).

## Uso

```bash
cd ~/tlaloc_ws && colcon build --packages-select tlaloc_navegacion && source install/setup.bash

# Mapa (arrancar en la zona de INICIO)
ros2 launch tlaloc_navegacion mapeo.launch.py
ros2 run tlaloc_navegacion teleop_tlaloc            # otra terminal
ros2 run nav2_map_server map_saver_cli -f ~/mapas/celda_v1
ros2 run tlaloc_navegacion pgm2png ~/mapas/celda_v1.pgm

# Navegación
mkdir -p ~/mapas && cp install/tlaloc_navegacion/share/tlaloc_navegacion/config/zonas.yaml ~/mapas/
ros2 launch tlaloc_navegacion navegacion.launch.py mapa:=$HOME/mapas/celda_v1.yaml
ros2 launch tlaloc_navegacion navegacion.launch.py mapa:=$HOME/mapas/celda_v1.yaml optix:=true
```

`optix_bridge` lee las credenciales de `~/.config/tlaloc/optix.env` (permisos 600); nunca van en el código.
