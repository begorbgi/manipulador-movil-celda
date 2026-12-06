# HW03 — Detección de personas con ROS 2 y OpenVINO

**Equipo 3 | 9 de noviembre de 2026**

## Descripción del proyecto

En esta tarea desarrollamos un sistema de detección de personas en tiempo real usando **ROS 2 Jazzy**, una **Intel NUC**, una cámara **Logitech Brio 100** y un **Intel Neural Compute Stick V1 (NCS1)**.

La cámara captura imágenes en alta definición. Un modelo **MobileNet-SSD**, ejecutado con **OpenVINO** en el NCS1, identifica a las personas presentes en cada imagen. Finalmente, el sistema dibuja recuadros y porcentajes de confianza sobre la imagen correspondiente.

El proyecto se organizó en tres nodos ROS 2 para mantener separadas la captura, la detección y la visualización.

## ¿Cómo funciona?

```text
Cámara HD (1280 × 720)
        |
        v
Nodo 1: hw03_camera
        |  /camera/image_raw
        +------------------------------+
        |                              |
        v                              v
Nodo 2: hw03_inference          Nodo 3: hw03_visualization
        |                              ^
        v                              |
OpenVINO + MobileNet-SSD               |
Docker + Intel NCS1                    |
        |                              |
        +---- /camera/detections ------+
                                       |
                                       v
                              /camera/annotated
                              Imagen con detecciones
```

| Componente | Función |
|---|---|
| **Nodo 1 — Cámara** | Captura imágenes a 1280 × 720 y aproximadamente 30 FPS. También ofrece un flujo comprimido mediante `image_transport`. |
| **Nodo 2 — Inferencia** | Envía imágenes a OpenVINO mediante un servidor local, recibe las detecciones y conserva la marca de tiempo de cada imagen. |
| **Nodo 3 — Visualización** | Busca la imagen que corresponde a cada detección usando su marca de tiempo y dibuja los recuadros. Se entrega la versión **v2**, que funciona aunque los mensajes lleguen en distinto orden. |

El procesamiento del modelo se realiza dentro de un contenedor Docker con **OpenVINO 2020.3.2**, utilizando el dispositivo **MYRIAD**. Para mostrar las imágenes en otra computadora se añadió un visor web opcional; este visor no forma parte de los tres nodos solicitados.

## Resultados principales

Durante las pruebas en la NUC se obtuvieron los siguientes valores aproximados:

| Medición | Resultado |
|---|---:|
| Captura de cámara | **29.94 FPS** |
| Publicación de detecciones | **9.66 Hz** |
| Imágenes con anotaciones | **9.03 Hz** |
| Tiempo habitual de comunicación e inferencia | **91–99 ms** por imagen |

Se comprobó la detección de personas en vivo y se llegó a probar una escena con hasta cuatro personas simultáneamente. Las cajas de detección fueron generalmente correctas, aunque podían presentar variaciones entre imágenes.

La cámara produce más imágenes de las que el modelo puede procesar. Por eso el Nodo 2 conserva la imagen más reciente y descarta imágenes anteriores cuando es necesario. Esto evita que las detecciones se acumulen con demasiado retraso.

## Contenido de la entrega

```text
HW03_Equipo3/
├── docs/
│   ├── README.md
│   ├── REPRODUCIBILIDAD.md
│   └── BITACORA_PRUEBAS.md
├── src/
│   ├── hw03_camera/
│   ├── hw03_inference/
│   └── hw03_visualization/
├── tools/
│   └── hw03_live_stream.py
└── Data/
    ├── Evidencia1.mp4
    ├── Evidencia2.mp4
    └── HW03_evidencia.jpg
```

- **`src/`** contiene los tres paquetes y el código necesario para ejecutarlos.
- **`mobilenet-ssd.xml` y `mobilenet-ssd.bin`** son los archivos del modelo en formato OpenVINO IR. No se incluye el modelo original en otro formato.
- **`Data/`** contiene los dos videos solicitados por el profesor y una imagen de apoyo. El primer video muestra la detección; el segundo incluye también las terminales.
- **`REPRODUCIBILIDAD.md`** explica cómo iniciar y comprobar el sistema.
- **`BITACORA_PRUEBAS.md`** resume las pruebas realizadas y los problemas que se resolvieron.

## Consideraciones

El sistema se probó en una NUC que ya tenía ROS 2, Docker y una imagen de OpenVINO configurada. **La imagen Docker no está incluida en el ZIP**, por lo que en otra computadora sería necesario preparar primero ese entorno.

Los archivos `.xml` y `.bin` del modelo se obtuvieron del material disponible en el laboratorio y se verificó su funcionamiento en MYRIAD. El procedimiento con el que se realizó originalmente su conversión a OpenVINO IR no quedó registrado en este proyecto.

**Resultado:** se logró integrar la cámara, la detección con el NCS1 y la visualización sincronizada en un mismo sistema ROS 2. El profesor revisó la demostración y dio su visto bueno al funcionamiento.
