# Visión con aprendizaje automático (HW03)

Antes del proyecto final, el equipo hizo un detector de personas en ROS 2 con MobileNet-SSD y OpenVINO sobre un Intel Neural Compute Stick (`hw03_deteccion_personas/`, con su propio README, bitácora y guía de reproducibilidad). `evaluar_personas.py` es el script con el que evaluamos ese detector.

**Por qué no se usa en el sistema final:** la pieza es un prisma gris que no pertenece a ninguna clase de COCO, el agarre necesita su centro con precisión cercana a 1 mm y no teníamos imágenes etiquetadas para reentrenar. Como la escena es fija (misma mesa, base acoplada a ±3 mm), usamos sustracción de fondo con dos tomas y triangulación; ese código está en [`../hw03_ws/src/hw_triangulation`](../hw03_ws/src/hw_triangulation).

Del paquete HW03 se conserva `hw03_camera`, que es el nodo de cámara del sistema final (`../hw03_ws/src/hw03_camera`).
