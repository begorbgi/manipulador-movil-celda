# Guía de reproducibilidad — HW03

**Equipo 3 | ROS 2 Jazzy + OpenVINO + Intel NCS1**

Esta guía explica cómo volver a ejecutar el sistema que se utilizó para las pruebas y los videos. Los comandos corresponden a la **Intel NUC del laboratorio, ya configurada**; no son instrucciones de instalación desde cero.

## 1. Antes de comenzar

Se necesita:

- Intel NUC con **Ubuntu 24.04 y ROS 2 Jazzy**.
- Cámara **Logitech Brio 100** conectada como `/dev/video0`.
- Intel Neural Compute Stick V1 conectado por USB.
- Docker con la imagen local **`ncs1-openvino:2020.3.2`** y permisos para acceder al USB.
- Los paquetes del proyecto ubicados en `~/hw03_ws/src/`.

El ZIP contiene los tres paquetes ROS 2 y el modelo convertido (`.xml` y `.bin`), **pero no incluye la imagen Docker ni una instalación de ROS 2**. Para repetir el proyecto en otra computadora primero habría que preparar esas dependencias.

Si se parte del código fuente sin compilar, ejecutar una vez:

```bash
cd ~/hw03_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select hw03_camera hw03_inference hw03_visualization
source install/setup.bash
```

Si ya se compiló y no se modificó el código, no es necesario repetir la compilación.

## 2. Iniciar el sistema (cuatro terminales)

Abrir cuatro terminales en la NUC, directamente o mediante SSH. En las pruebas se utilizó la dirección `10.43.94.69`, que **puede cambiar** al conectarse a otra red.

### Terminal 1 — OpenVINO y NCS1

Este proceso ejecuta MobileNet-SSD en el dispositivo **MYRIAD** y atiende las solicitudes del Nodo 2. Es importante iniciar Docker desde la carpeta indicada porque se comparte con el contenedor.

```bash
cd ~/hw03_ws/src/hw03_inference
sudo docker run --rm -it \
  --network=host \
  -e LD_LIBRARY_PATH=/opt/intel/openvino/deployment_tools/ngraph/lib:/opt/intel/openvino/deployment_tools/inference_engine/lib/intel64:/opt/intel/openvino/deployment_tools/inference_engine/external/tbb/lib \
  --user "$(id -u):$(id -g)" \
  --group-add "$(getent group plugdev | cut -d: -f3)" \
  --cap-drop=ALL \
  --security-opt=no-new-privileges \
  --device-cgroup-rule='c 189:* rwm' \
  --mount type=bind,src=/dev/bus/usb,dst=/dev/bus/usb \
  --mount type=bind,src=/run/udev,dst=/run/udev,readonly \
  --mount "type=bind,src=$PWD,dst=/work,readonly" \
  ncs1-openvino:2020.3.2 \
  python3 /work/openvino_worker/tcp_worker.py
```

El inicio correcto muestra mensajes similares a:

```text
Dispositivo: MYRIAD
Modelo cargado correctamente
Servidor persistente en puerto 5055
```

### Terminal 2 — Cámara (Nodo 1)

```bash
cd ~/hw03_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch hw03_camera camera.launch.py
```

Esto inicia la cámara y la publicación comprimida mediante `image_transport`.

### Terminal 3 — Visualización (Nodo 3)

```bash
cd ~/hw03_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run hw03_visualization visualization_node
```

Debe aparecer un mensaje que indique **`Nodo 3 v2 iniciado`**.

### Terminal 4 — Detecciones (Nodo 2)

```bash
cd ~/hw03_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run hw03_inference inference_node
```

Cuando se conecte al contenedor debe mostrar **`Conexion TCP establecida con Docker`**. Después comenzarán a aparecer los contadores de imágenes procesadas y personas detectadas.

**Orden recomendado:** Docker → cámara → visualización → inferencia. Mantener abiertas las cuatro terminales mientras se utiliza el sistema.

## 3. Comprobar que los nodos están funcionando

En otra terminal de la NUC, ejecutar:

```bash
source /opt/ros/jazzy/setup.bash
source ~/hw03_ws/install/setup.bash
ros2 topic list
```

Los temas principales son:

| Tema | Contenido |
|---|---|
| `/camera/image_raw` | Imagen original de la cámara |
| `/camera/image_transport/compressed` | Imagen comprimida publicada por `image_transport` |
| `/camera/detections` | Personas y recuadros detectados |
| `/camera/annotated` | Imagen con los recuadros dibujados |

Para medir la frecuencia de un tema, por ejemplo:

```bash
ros2 topic hz /camera/annotated
```

Detener la medición con `Ctrl+C`, sin cerrar los nodos principales. En las pruebas finales se observaron aproximadamente **30 FPS** en cámara, **9.66 Hz** en detecciones y **9.03 Hz** en imágenes anotadas.

## 4. Ver las detecciones desde Windows (opcional)

El visor permite mostrar las detecciones desde otra computadora sin conectar un monitor a la NUC. **No cambia el funcionamiento de los tres nodos**.

En una terminal adicional de la NUC:

```bash
source /opt/ros/jazzy/setup.bash
source ~/hw03_ws/install/setup.bash
python3 ~/hw03_ws/hw03_live_stream.py
```

Si se trabaja desde una copia recién extraída del ZIP, el mismo script se encuentra en `tools/hw03_live_stream.py`; puede ejecutarse desde esa ruta.

En **PowerShell de Windows**, abrir otra terminal y mantener activo este túnel SSH:

```powershell
ssh -N -L 8765:127.0.0.1:8765 ciberfisicos1@10.43.94.69
```

Finalmente, abrir en el navegador:

**http://localhost:8765**

El visor muestra una versión comprimida y reducida para facilitar la transmisión por red. Los datos publicados dentro de ROS 2 mantienen su configuración original.

## 5. Problemas frecuentes

| Mensaje o situación | Qué revisar |
|---|---|
| `Connection refused` en Nodo 2 | Confirmar que la Terminal 1 esté activa y muestre el servidor en el puerto 5055. |
| No aparece `MYRIAD` | Revisar conexión USB del NCS1 y acceso al dispositivo desde Docker. |
| No hay imágenes de cámara | Comprobar `/dev/video0` y que otra aplicación no esté usando la cámara. |
| No aparece la imagen anotada | Verificar que estén activos los tres nodos y que el Nodo 2 esté recibiendo respuestas. |
| `No such file` al iniciar el visor | Usar la ruta guardada en `~/hw03_ws/hw03_live_stream.py` o el archivo de `tools/`. |
| `No route to host` por SSH | Confirmar la IP actual de la NUC y la conexión de red antes de cambiar configuraciones. |

Para terminar una prueba, detener cada proceso con `Ctrl+C` en su terminal. No es necesario modificar la red ni reinstalar Docker para un arranque normal.

## 6. Evidencias y archivos de apoyo

La carpeta `Data/` contiene los dos videos de demostración y una imagen de las detecciones. Los archivos **`mobilenet-ssd.xml`** y **`mobilenet-ssd.bin`** están en `src/hw03_inference/models/`.

Si se desea repetir las mediciones de OpenVINO con una y dos solicitudes, se incluye `src/hw03_inference/openvino_worker/benchmark_async.py`. Esta prueba es opcional y **no debe ejecutarse al mismo tiempo que el servidor principal**, porque ambos necesitan utilizar el NCS1.
