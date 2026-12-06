# Bitácora de pruebas — HW03

**Equipo 3 | Pruebas del 6 al 9 de noviembre de 2026**

En esta bitácora reunimos las pruebas más importantes del proyecto, los problemas encontrados y los ajustes que permitieron completar la integración. Se incluyen los resultados finales y algunos experimentos que ayudaron a tomar decisiones.

## 1. Cámara y publicación de imágenes

Primero comprobamos que la NUC reconociera la cámara Logitech Brio 100 y el Intel Neural Compute Stick V1. La cámara podía capturar video **1280 × 720 a aproximadamente 30 FPS**.

Probamos el paquete `v4l2_camera`, pero no aceptó directamente el formato MJPG utilizado para obtener la resolución HD. Con otro formato conseguimos publicar imágenes, aunque a **640 × 480**.

Para conservar la resolución solicitada, desarrollamos `hw03_camera`, un nodo basado en OpenCV. Con él se obtuvieron aproximadamente **29.94 FPS** en 1280 × 720. También se configuró `image_transport` para publicar imágenes comprimidas; fue necesario ajustar el modo de comunicación (*QoS*) a `best_effort`.

**Resultado:** captura HD estable y publicación de imágenes sin perder la frecuencia de la cámara.

## 2. Modelo de detección y OpenVINO

Utilizamos MobileNet-SSD en formato **OpenVINO IR**, mediante los archivos `mobilenet-ssd.xml` y `mobilenet-ssd.bin`. Para ejecutarlo en el NCS1 se trabajó con OpenVINO 2020.3.2 dentro de Docker.

Antes de integrar ROS 2, hicimos pruebas con imágenes independientes para comprobar que el dispositivo **MYRIAD** procesaba el modelo correctamente. Después desarrollamos un servidor TCP que recibe imágenes JPEG, realiza la inferencia y devuelve las detecciones.

Entre las mediciones realizadas destacan:

| Prueba | Resultado |
|---|---:|
| 20 imágenes procesadas por TCP y MYRIAD | **20/20 correctas** |
| Inferencia en esa prueba secuencial | **84.67 ms** de media |
| OpenVINO con una solicitud | **11.64 FPS** |
| OpenVINO con dos solicitudes | **12.90 FPS** |

La prueba con dos solicitudes mejoró ligeramente la frecuencia, pero aumentó el tiempo medio de respuesta por solicitud (de **84.43 ms** a **149.66 ms**). Se mantuvo una solicitud en el sistema final, dando prioridad a la respuesta de cada imagen.

**Nota técnica:** el worker final utiliza `async_infer()` y espera su resultado con `wait(-1)` antes de iniciar la siguiente solicitud. La inferencia se realiza en un hilo separado del nodo ROS 2, pero **no se ejecutan varias solicitudes del modelo al mismo tiempo** en la versión entregada.

Los archivos IR proceden del material del laboratorio. Su ejecución en MYRIAD quedó comprobada; no se conserva un registro del proceso original de conversión.

## 3. Integración del Nodo 2

El Nodo 2 recibe las imágenes de la cámara y se comunica con Docker mediante una conexión TCP local. Al recibir las detecciones, las publica en `/camera/detections` utilizando **la misma marca de tiempo de la imagen de origen**.

En una prueba continua se registraron **1,500 imágenes procesadas**, con tiempos habituales de comunicación e inferencia de **91 a 99 ms**. La frecuencia de publicación se estabilizó alrededor de **9.66 Hz**.

Como la cámara captura casi 30 imágenes por segundo y la inferencia procesa cerca de 10, el nodo reemplaza imágenes pendientes por otras más recientes. **Estos descartes son parte del diseño**, no indican que el modelo esté fallando.

## 4. Sincronización y visualización

La primera versión del Nodo 3 podía perder coincidencias cuando una detección llegaba antes que su imagen. Para resolverlo se creó la **versión v2**, que guarda temporalmente ambos tipos de mensajes y los empareja utilizando la marca de tiempo y el identificador de la cámara.

Durante las pruebas finales se observaron:

- **9.03 Hz** de imágenes anotadas en `/camera/annotated`.
- Más de **3,600 imágenes anotadas** en una ejecución.
- Recuadros verdes y porcentajes de confianza dibujados sobre las personas detectadas.
- Pruebas visuales con hasta **cuatro personas** en escena.

El nodo elimina imágenes antiguas cuando sus buffers se llenan. Esto es esperable porque recibe más imágenes que detecciones. En el registro revisado no se contabilizaron detecciones eliminadas por ese motivo, aunque ese dato por sí solo no demuestra que no exista ninguna pérdida.

## 5. Problemas encontrados y soluciones

| Situación | Qué hicimos |
|---|---|
| `v4l2_camera` no admitía MJPG en HD | Creamos un nodo de cámara con OpenCV. |
| El tema comprimido no recibía imágenes | Corregimos el remapeo y el QoS de `image_transport`. |
| OpenVINO no encontraba correctamente el NCS1 | Ajustamos el acceso USB, los permisos y los montajes de Docker. |
| El Nodo 2 mostraba `Connection refused` | Iniciamos primero el servidor TCP dentro de Docker. |
| El Nodo 3 no encontraba algunas imágenes | Cambiamos la sincronización a buffers para imágenes y detecciones (v2). |
| El visor web desapareció después de reiniciar | Lo guardamos en una ubicación permanente del workspace, en lugar de `/tmp`. |
| Un archivo de respaldo tenía un error de indentación | Lo excluimos del ZIP; el ejecutable funcional no presentó ese problema. |

## 6. Evidencia y resultado final

La imagen `Data/HW03_evidencia.jpg` muestra una captura de **1280 × 720** con tres personas identificadas y porcentajes de confianza visibles. También se prepararon los dos videos de evidencia solicitados:

- **`Evidencia1.mp4`**: detecciones en pantalla completa (aproximadamente 34.4 s).
- **`Evidencia2.mp4`**: detecciones acompañadas de las terminales (aproximadamente 29.9 s).

En conjunto, las pruebas confirmaron que los tres nodos podían ejecutarse simultáneamente en la NUC y generar detecciones en vivo mediante el NCS1. El profesor revisó la demostración y confirmó que el funcionamiento era adecuado.

Como aspectos a considerar, la frecuencia de detección es menor que la de captura y los recuadros pueden variar según la escena. No se realizó una medición formal de precisión del modelo ni una prueba exhaustiva de rendimiento de larga duración.
