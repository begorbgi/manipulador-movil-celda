# hw_triangulation

Paquete ROS 2 Jazzy (ament_python) que **toma dos fotos con una sola camara**
desde dos posiciones separadas por una traslacion horizontal conocida,
**triangula la cara superior de un prisma de aluminio** y publica su posicion
en el marco de la camara para que un robot la use despues.

> Estado (30-11-2026): pruebas unitarias y simulacion OK. Con **fotos reales**
> del montaje final (robot), procesadas offline con el mismo codigo del nodo
> (`replay_triangulation`): pieza fija, 5 pares → desv. 0.2 mm; validacion con
> tablero RMS 0.35 mm. **Falta correr el nodo en vivo en la NUC con esta
> version** (ver `docs/BITACORA_TRIANGULACION.md`).

## 1. Modelo y supuestos

| Concepto | Valor por defecto | Estado |
|---|---|---|
| Camara | Logitech Brio 100, 1280x720 MJPG 30 FPS, publicada por `hw03_camera` | real |
| Origen | La camara en la **toma 1** es el origen hipotetico `(0, 0, 0)` con rotacion identidad | supuesto |
| Toma 2 | **Montaje final (30-11-2026):** el robot sube/baja la camara (inclinada ~34° bajo la horizontal) **sin girarla** → base con componentes en y y z del marco optico (ver §3.3) | supuesto |
| Base (`baseline_m`) | `[0.00238, −0.08904, −0.04438]` m, rotacion `[−0.150, −0.190, 0.038]`° (fondo A → fondo B), RMS 0.38 mm. La medicion anterior del 30-11 era `[0.00335, −0.08098, −0.05644]` m | **medida 2-12 (final)** |
| Fondos | Uno por toma (`background_per_shot: true`): pose A y pose B | — |
| Alineacion | Cada toma se alinea con el fondo de su pose (`align.*`, `pipeline.py`): corrige el cambio de inclinacion entre visitas del robot (hasta ~0.5°, 0–13 px) | medido 30-11 |
| Punto (pieza final) | `centroid_method: plate_quad` = cruce de diagonales de la placa superior | medido 30-11 |
| Distancia camara-objeto | 0.50 m (`distance_m`) | parametro |
| Intrinsecos K | `config/camera_intrinsics.yaml`: fx 1343.1, fy 1351.7, cx 623.9, cy 342.2, RMS 0.69 px (si falta: placeholders 1325/640/360) | **calibrada 19-11** |
| Punto reportado | Centroide de la **cara superior** (7 cm sobre la mesa) | — |
| Transformada camara-gripper | — | **no implementada** |

Convencion optica (REP 103, `camera_optical_frame`): **x a la derecha, y hacia
abajo, z hacia adelante**, en metros. El resultado esta expresado en el marco
de la toma 1.

### Triangulacion por punto medio (`geometry.py`)

```
Rayo 1: O1 = (0,0,0),     d1 = normalize(K^-1 [u1, v1, 1])
Rayo 2: O2 = baseline_m,  d2 = R · normalize(K^-1 [u2, v2, 1])
min_{s,t} |(O1 + s d1) − (O2 + t d2)|   →   P = punto medio
```

Validaciones:

* `|v2 − v1| > max_v_shift_px` (3 px) → **rechazo**. Con movimiento puro en x,
  la fila del objeto no cambia; si cambia hubo movimiento en y o rotacion.
* `|d1 × d2| < min_parallax_sin` (1e-3) → **rechazo** (rayos casi paralelos).
* `P.z ≤ 0` → **rechazo** (detras de la camara).
* Distancia entre rayos `> max_ray_gap_m` (5 mm) → **aviso**.

Sensibilidad: `σZ ≈ Z² / (f·b) · σd`. Con Z = 0.5 m, b = 0.10 m, f = 1000 px y
ruido de 0.5 px por coordenada, la prueba Monte Carlo da **≈ 1.8 mm RMS**.
Un error de 1 mm en la base produce ≈ 1 % de error en Z (5 mm a 50 cm), por eso
la base debe medirse.

### Deteccion (`detector.py`)

El aluminio arenado es gris y la mesa es reflejante, asi que **no se usa
umbral de color (HSV)**. Detector por defecto: resta de fondo.

1. Se guarda una imagen de la mesa vacia (fondo).
2. `|gris − fondo|` → umbral (Otsu con piso `min_diff_threshold`, o fijo con
   `diff_threshold`) → apertura/cierre morfologico.
3. Contorno mas grande con area `≥ min_area_px`.
4. **Cara superior** = componente mas grande, brillante (Otsu dentro del blob)
   y uniforme (desv. est. local ≤ `top_face_max_local_std`). Si no se
   encuentra, se usa el centroide del blob completo **con aviso**.
5. **Reflejo**: si el alto del blob supera `reflection_ratio ×
   fy·object_height_m/distance_m`, se avisa, se reporta en el JSON y la cara
   superior se busca solo en la parte alta del blob. Con
   `reject_on_reflection: true` la toma se rechaza.

La interfaz `ObjectDetector` permite reemplazar el detector por uno de
marcadores o DNN sin tocar el nodo.

## 2. Interfaz ROS

| Tipo | Nombre | Descripcion |
|---|---|---|
| Sub | `/camera/image_raw` (`sensor_msgs/Image`, QoS sensor data) | Solo se guarda la ultima imagen (capacidad 1). El nodo **no abre** `/dev/video0`. |
| Pub | `/triangulation/object_position` (`geometry_msgs/PointStamped`) | `frame_id = camera_optical_frame`, `stamp` = stamp de la toma 2 |
| Srv | `/triangulation/capture_background` (`std_srvs/Trigger`) | Guarda el fondo 1 (mesa vacia, **pose A**) y reinicia las tomas |
| Srv | `/triangulation/capture_background_2` | Guarda el fondo 2 (mesa vacia, **pose B**). Obligatorio con `background_per_shot: true` |
| Srv | `/triangulation/capture` | Sin fondo: guarda el fondo. Luego: llamada 1 = toma 1, llamada 2 = toma 2 + triangulacion. Tras un exito vuelve a la toma 1 |
| Srv | `/triangulation/reset` | Borra las tomas guardadas |
| Srv | `/triangulation/debug_snapshot` | Guarda `*_raw.png`, `*_annotated.png` y `*.json` en `~/triangulation_debug/` del NUC (deteccion con el fondo 1) |
| Srv | `/triangulation/debug_snapshot_2` | Igual, con el fondo 2 (usar en la pose B) |

Cada servicio espera (hasta `frame_wait_timeout_s`, 1 s) una imagen con
`header.stamp` **posterior a la llamada** —asi nunca se usa una imagen tomada
mientras la camara se movia— y ademas exige `ahora − header.stamp <
max_frame_age_s` (0.15 s). Si no llega, la toma se rechaza con la edad de la
ultima imagen. El nodo usa `MultiThreadedExecutor` para seguir recibiendo
imagenes durante esa espera.

Al arrancar, el nodo revisa que no exista otro `/hw_triangulation`; si existe
registra un ERROR (dos instancias duplicarian cada llamada de servicio).

Si la triangulacion se rechaza, la toma 1 se **conserva**: llamar `capture`
repite la toma 2, o `reset` para empezar de nuevo.

Ejemplo de mensaje publicado:

```yaml
header:
  stamp: {sec: 1763490000, nanosec: 123456789}
  frame_id: camera_optical_frame
point: {x: 0.0312, y: -0.0198, z: 0.5004}
```

Con `save_shots: true` cada toma y cada resultado se guardan tambien en
`~/triangulation_debug/` (imagenes, deteccion y JSON con K, base, pixeles,
gap, paralaje, |v2 − v1| y distancia epipolar).

Validaciones de la toma 2: `max_epipolar_px` (3 px) rechaza si el centroide
de la toma 2 no cae en su linea epipolar; para traslacion pura en x equivale
a |v2 − v1|, que queda desactivada (`max_v_shift_px: 0`). **Limitacion:** ni
la epipolar ni el gap detectan un error en la *inclinacion* o en la
*longitud* de la base (2° de inclinacion ≈ 20 mm de error y < 1 px de
epipolar), por eso la base se mide con el tablero (§3.3).

## 3. Calibracion

### 3.1 Intrinsecos (tablero de ajedrez con fiducial)

Tablero del equipo: **24 × 14 cuadros de 10.0 mm → 23 × 13 esquinas
interiores** (contado en una imagen real el 18-11-2026; la estimacion
inicial 22 × 16 era incorrecta). Area cuadriculada: 240 × 140 mm
(**medida con regla por el equipo: 24 × 14 cm**).

Tiene un **fiducial** (dos barras blancas en el centro) que borra esquinas
interiores, asi que **ningun detector de OpenCV encuentra el tablero
completo**. `detect_board` usa `findChessboardCornersSB` con
`CALIB_CB_LARGER` desde patrones semilla pequenos y conserva la **region
rectangular limpia mas grande** (p. ej. 13 × 13 o 23 × 7 esquinas). Cada
imagen aporta esa region con sus propias coordenadas planas; para Zhang es
valido porque la pose se estima por imagen y cada vista puede tener distinto
numero de puntos. Cada deteccion se **valida** (celdas casi cuadradas y
patron de ajedrez real en los centros de celda) porque SB puede devolver
rejillas falsas con celdas del doble de ancho; si falla, se prueba otra
semilla. Solo se necesita la camara corriendo, **no** el nodo de
triangulacion. El visor (§4.2b) muestra en verde las esquinas detectadas.

1. Contar el tablero con una imagen:
   ```bash
   ros2 run hw_triangulation capture_calibration --ros-args \
       -p snapshot_only:=true -p out_dir:=$HOME/triangulation_debug/calibration_probe
   ros2 run hw_triangulation calibrate_camera \
       --probe $(ls -t ~/triangulation_debug/calibration_probe/*.png | head -1)
   # -> Tablero completo: 24 x 14 cuadros -> 23 x 13 esquinas interiores
   ```
**El tablero debe ser rigido y plano.** Una hoja suelta o dentro de una
mica se dobla al inclinarla con la mano (medido el 18-11-2026: 2–5 px de
deformacion en todas las vistas inclinadas), y sin vistas inclinadas la
focal no queda determinada. Pegar la hoja sin mica sobre una superficie
rigida (carton grueso, foam board, tabla de clip) y, de preferencia,
apoyarla en objetos para cada inclinacion en vez de sostenerla.

2. Captura automatica de ~20 imagenes. Guarda una imagen solo si hay una
   region valida del tablero, quieta y en una posicion/tamano/angulo nuevos;
   la persona solo mueve el tablero y pausa ~2 s en cada posicion (cubrir
   centro, esquinas y bordes de la imagen, con inclinaciones de ±20–30°):
   ```bash
   ros2 run hw_triangulation capture_calibration --ros-args -p count:=20
   ```
   Con el visor abierto (§4.2b), un letrero abajo indica que hacer:
   **QUIETA...** (amarillo, mantener), **FOTO n/20 - MUEVETE** (verde),
   **POSICION REPETIDA - MUEVETE** o **NO SE VE EL TABLERO** (rojo). Los
   recuadros azules son las fotos ya guardadas y el minimapa 3 × 3 marca en
   verde las zonas de la imagen ya cubiertas. El capturador publica su
   estado en `/calibration/status` (`std_msgs/String`, JSON).
3. Calibrar (escribe `config/camera_intrinsics.yaml`, imagenes anotadas y
   error por imagen) y recompilar:
   ```bash
   cd ~/hw03_ws/src/hw_triangulation
   ros2 run hw_triangulation calibrate_camera \
       --images '~/triangulation_debug/calibration/*_calib*.png' \
       --square-size-m 0.010 \
       --annotate-dir ~/triangulation_debug/calibration/annotated \
       --output config/camera_intrinsics.yaml
   cd ~/hw03_ws && colcon build --symlink-install --packages-select hw_triangulation
   ```
   El nodo carga ese archivo si existe (y corrige distorsion de los pixeles);
   si no, usa los PLACEHOLDER y lo avisa en el log. RMS esperado < 0.5 px;
   si una imagen tiene error mucho mayor que las demas, quitarla y repetir.
   Para un tablero sin fiducial se puede pasar `--cols/--rows` (esquinas
   interiores) y se intenta primero el detector clasico con el tablero
   completo.

### 3.2 Detector

1. Fijar exposicion/balance/enfoque en manual (`scripts/lock_camera.sh`).
2. `capture_background` con la mesa vacia.
3. Colocar el prisma, `debug_snapshot`, copiar los archivos a WSL y revisar
   `*_annotated.png` (verde = mascara, rectangulo verde = blob, rectangulo
   azul = cara superior, cruz roja = centroide) y el JSON
   (`blob_area_px`, `threshold_used`, `reflection_suspected`, `method`).
4. Ajustar en `config/triangulation.yaml`: `min_area_px` (≈ 30–50 % del area
   real del blob), `diff_threshold` si Otsu falla, `top_face_max_local_std` si
   la cara superior no aparece, `reflection_ratio` si hay falsos avisos.
   Los cambios se aplican con `ros2 param set` o reiniciando el nodo.

### 3.3 Base A → B con el tablero (`measure_baseline`)

**Con alineacion activa (`align.enabled: true`) usar siempre
`--ref-a FONDO_A_raw.png --ref-b FONDO_B_raw.png`**: las esquinas de cada
foto se llevan al marco del fondo de su pose, asi la base es la de fondo A →
fondo B, la misma que usa el nodo. `--all-combinations` usa todos los pares
A × B. La linea recomendada es la de menor RMS en la validacion (con las
fotos del 30-11 fue la base del tablero, 98.8 mm; la longitud del robot,
100 mm, daba +1.3 % de error de escala).

Con la camara en el robot la base depende de su inclinacion. Se mide:

1. Tablero **acostado e inmovil** sobre la mesa, donde ira la pieza.
2. Robot a la pose A → `debug_snapshot`; pose B → `debug_snapshot`;
   repetir el par 3 veces (sin tocar el tablero).
3. En la NUC (o en WSL con los `*_raw.png` copiados):

```bash
ros2 run hw_triangulation measure_baseline \
    --a ~/triangulation_debug/tablero/A*_raw.png \
    --b ~/triangulation_debug/tablero/B*_raw.png \
    --robot-move-mm 100 --output ~/triangulation_debug/baseline.yaml
```

Por cada par: `solvePnP` en A y en B → centro de la camara B en el marco de
A (`baseline_m`) y rotacion entre tomas (`rotation_deg`, debe ser ~0 si el
robot conserva la orientacion). Tambien reporta el angulo eje optico–mesa y la
componente de la base en el plano de la mesa (≈ 0 si el robot sube
perpendicular a la mesa). Las rejillas de A y B se alinean solas (el detector
da origen y orientacion arbitrarios por imagen).

**Validacion:** triangula las esquinas comunes con el mismo metodo del nodo y
compara distancias de ≥ 10 cuadros contra 10 mm/cuadro (error medio, RMS,
maximo y gap). Lo hace con la base del tablero y con la "base robot"
(direccion del tablero, longitud `--robot-move-mm`). Imprime las lineas
`baseline_m` / `rotation_deg` para el YAML.

En simulacion (tablero a 0.45 m, 34°, subida de 10 cm): base recuperada con
error < 0.1 mm, distancias con RMS < 0.5 mm (`test/test_baseline.py`).

### 3.4 Repetir un experimento con fotos guardadas (`replay_triangulation`)

Mismo codigo que el nodo (detector, alineacion, validaciones del YAML):

```bash
ros2 run hw_triangulation replay_triangulation \
    --bg-a FONDO_A_raw.png --bg-b FONDO_B_raw.png \
    --pairs A1_raw.png B1_raw.png A2_raw.png B2_raw.png \
    --baseline-yaml baseline.yaml [--no-align] [--method top_face]
```

Fotos del 30-11 (5 pares, pieza fija a ~566 mm): desv. (x, y, z) = 0.16,
0.07, 0.22 mm con alineacion + `plate_quad`; sin alineacion z variaba 9 mm
(rango 21 mm); con `top_face` 5 de 6 pares se rechazaban (epipolar 4–40 px).

## 4. REPRODUCIBILIDAD

Variables (ajustar): `NUC=ciberfisicos1@10.43.94.69` (la IP puede cambiar
al cambiar de red; verificar con `ping`).

### 4.0 Acceso SSH por llave (una vez por sesion de WSL)

La llave `~/.ssh/id_ed25519` de WSL tiene frase de contraseña. Se carga en un
`ssh-agent` con **socket fijo**, para que cualquier terminal (incluida la de
Claude Code) pueda usarla sin conocer la frase:

```bash
# En una terminal de WSL (la frase la escribe la persona, nunca se guarda):
export SSH_AUTH_SOCK="$HOME/.ssh/agent.sock"
[ -S "$SSH_AUTH_SOCK" ] || ssh-agent -a "$SSH_AUTH_SOCK" >/dev/null
ssh-add ~/.ssh/id_ed25519
# Solo la primera vez: instalar la llave publica en la NUC (pide la
# contraseña de ciberfisicos1):
ssh-copy-id -i ~/.ssh/id_ed25519.pub ciberfisicos1@10.43.94.69
# Comprobar (sin pedir nada):
ssh -o BatchMode=yes ciberfisicos1@10.43.94.69 'echo ok'
```

En cualquier otra terminal basta `export SSH_AUTH_SOCK="$HOME/.ssh/agent.sock"`.
Si `ssh-add -l` dice `The agent has no identities`, falta `ssh-add`; si dice
`Could not open a connection`, el agente no esta corriendo (al reiniciar WSL
hay que repetir los tres primeros comandos). Si `ssh-add` deja un socket
viejo sin agente, borrar `~/.ssh/agent.sock` y repetir.

### 4.1 Sincronizar y compilar (desde WSL)

```bash
rsync -av ~/camera_ws/src/hw_triangulation/ $NUC:~/hw03_ws/src/hw_triangulation/
ssh $NUC 'cd ~/hw03_ws && source /opt/ros/jazzy/setup.bash && \
  colcon build --symlink-install --packages-select hw_triangulation && \
  source install/setup.bash && \
  colcon test --packages-select hw_triangulation && colcon test-result --verbose'
```

### 4.2 Sesiones tmux en el NUC

Solo un proceso puede abrir `/dev/video0`: detener cualquier sesion de camara
previa (`tmux ls`, `tmux kill-session -t cam`). Requiere `tmux` en la NUC
(no venia instalado el 18-11-2026: `sudo apt install tmux`, con autorizacion).

```bash
ssh $NUC
tmux new-session -d -s cam "source /opt/ros/jazzy/setup.bash && source ~/hw03_ws/install/setup.bash && ros2 launch hw03_camera camera.launch.py"
tmux new-session -d -s tri "source /opt/ros/jazzy/setup.bash && source ~/hw03_ws/install/setup.bash && ros2 launch hw_triangulation triangulation.launch.py"
source /opt/ros/jazzy/setup.bash && source ~/hw03_ws/install/setup.bash
ros2 topic hz /camera/image_raw          # ~30 Hz esperado
ros2 node list | grep -c hw_triangulation  # debe ser 1
bash ~/hw03_ws/install/hw_triangulation/share/hw_triangulation/scripts/lock_camera.sh /dev/video0
tmux capture-pane -p -t tri | tail -20   # ver log del nodo
```

### 4.2b Visor en vivo (navegador de Windows)

Basado en `tools/hw03_live_stream.py` de HW03. Muestra `/camera/image_raw`
(~8 FPS, 960 px de ancho) y escucha solo en `127.0.0.1` de la NUC. Con
`overlay:=checkerboard` dibuja en verde las esquinas de la region valida
del tablero (detector con fiducial, en un hilo aparte) y avisa en
verde/rojo (util durante la calibracion).

```bash
# En la NUC (con la camara corriendo):
tmux new-session -d -s view "source /opt/ros/jazzy/setup.bash && source ~/hw03_ws/install/setup.bash && ros2 run hw_triangulation live_view --ros-args -p overlay:=checkerboard"
# En WSL (con el agente cargado, §4.0); dejarlo abierto:
ssh -N -L 8766:127.0.0.1:8766 ciberfisicos1@10.43.94.69
```

Abrir **http://localhost:8766** en el navegador de Windows (WSL2 reenvia
`localhost` a Windows). Sin overlay: `-p overlay:=none`. Detener:
`tmux kill-session -t view`.

### 4.3 Secuencia de prueba

**Montaje final (robot, poses A y B):**

```bash
# a) Mesa vacia: fondo en cada pose
#    robot -> A
ros2 service call /triangulation/capture_background std_srvs/srv/Trigger
#    robot -> B
ros2 service call /triangulation/capture_background_2 std_srvs/srv/Trigger
# b) Base medida (salida de measure_baseline, §3.3)
#    (ya estan en config/triangulation.yaml; solo si se volvio a medir)
ros2 param set /hw_triangulation baseline_m "[0.00335, -0.08098, -0.05644]"
ros2 param set /hw_triangulation rotation_deg "[-0.025, -0.262, 0.045]"
# c) Colocar la pieza; robot -> A: toma 1; robot -> B: toma 2
ros2 service call /triangulation/capture std_srvs/srv/Trigger
ros2 service call /triangulation/capture std_srvs/srv/Trigger
```

`ros2 param set` necesita numeros con punto decimal (`0.0`, no `0`).
Cambiar `background_per_shot` o la base no requiere recompilar.

**Montaje anterior (traslacion en x a mano):**

```bash
# a) Mesa vacia
ros2 service call /triangulation/capture_background std_srvs/srv/Trigger
# b) Colocar el prisma
ros2 service call /triangulation/debug_snapshot std_srvs/srv/Trigger
# (opcional) fijar la base medida
ros2 param set /hw_triangulation baseline_m "[0.10, 0.0, 0.0]"
# c) Toma 1, mover la camara la base medida en +x, toma 2
ros2 service call /triangulation/capture std_srvs/srv/Trigger
ros2 service call /triangulation/capture std_srvs/srv/Trigger
# d) Resultado (en otra terminal antes de la toma 2, o --once despues)
ros2 topic echo /triangulation/object_position
```

```bash
# e) Desde WSL: traer archivos de depuracion
mkdir -p ~/camera_ws/debug && scp "$NUC:~/triangulation_debug/*" ~/camera_ws/debug/
```

**Sentido del movimiento:** `baseline_m` es la posicion de la toma 2 en el
marco de la toma 1. Mover la camara hacia **su derecha** (+x optico) da
`bx > 0`; hacia su izquierda, `bx < 0`. Un signo incorrecto da Z negativa
(rechazo "detras de la camara").

## 5. Estado final (3 de diciembre de 2026)

* **Probado en vivo en la NUC** con alineacion ECC + `plate_quad` y `separar_ksize` 15:
  18 disparos reales, 474 ms (toma A) / 436 ms (toma B) de media y 0 detecciones
  erroneas (ver el README principal, seccion de vision).
* **Camara → gripper:** no se calibro una transformada mano-ojo de 6 GDL. La rutina
  (`tlaloc_navegacion/rutina.py`) usa una **referencia diferencial**: guarda el punto
  triangulado con la pieza en su posicion ensenada (`maps/rutina_calib.yaml`) y corrige
  el agarre con la diferencia, rotada 9.7 grados y con el cabeceo de la camara de 29.3
  grados. El bloque PLACEHOLDER de `config/triangulation.yaml` sigue sin usarse.
* `distance_m` / `object_height_m` solo los usa la prueba de reflejo del detector.
* Si cambian las poses A/B o el soporte de la camara hay que volver a medir la base
  (`ros2 run hw_triangulation measure_baseline`, §3.3) y la referencia de agarre.
