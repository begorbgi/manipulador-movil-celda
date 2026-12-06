# Historial del firmware de la base (S32K344)

Firmware escrito por Rosalía Begoña Gutiérrez Ize. Esta es la versión en español del encabezado de `src/main.c`.

| Versión | Fecha | Cambio |
|---|---|---|
| Primeras pruebas | nov | Ethernet + lwIP + MQTT publicando solo el estado, con motores apagados. El enlace PHY tarda unos 4 s en levantarse |
| — | 22 nov | Primera prueba de comunicación de 10 min: pausas de ~150 ms cada 5 s por el diagnóstico en UART. De ahí salieron dos cambios: diagnóstico cada 30 s y publicación de encoders con periodo fijo |
| — | 24 nov | Pruebas de banco con el proyecto que el paquete de pruebas llama `v31_final` (ver `../../pruebas/RESULTADOS.md`) |
| v28 | 24 nov | Recuperación de la IMU: si deja de responder, se reconfigura |
| v29 | 26 nov | Robot volteado (ruedas en X). Encoders reasignados por posición: `FL=idx1(-1) FR=idx0(+1) RL=idx3(-1) RR=idx2(+1)`; traseras `RL=0x81 M2`, `RR=0x81 M1` |
| v30 | 26 nov | Las cuentas Omron se leen justo antes de publicar `tlaloc/encoders`, para que `uptime_ms` corresponda al instante de la lectura (antes podían ir hasta 10 ms atrasadas y metían ruido en la velocidad calculada en ROS) |
| v32 | 1 dic | Batería: si el ADC no da un dato válido, `tlaloc/status` usa el voltaje de las RoboClaw. Campos nuevos: `batt_src`, `batt_rc_mV`, `batt_adc_inst_mV` |

La versión que está en esta carpeta es la v32, la que se usó en las corridas finales.
