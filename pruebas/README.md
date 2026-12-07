# Pruebas de la base y de la comunicación NUC–Tlaloc (tarjeta S32K344)

Aquí están los métodos, los resultados, los scripts y **los datos crudos** de las pruebas de la base móvil, de la comunicación MQTT entre la NUC y la tarjeta S32K344, y del EKF. El detalle de cada prueba está en [`RESULTADOS.md`](RESULTADOS.md).

Responsable de las pruebas: Rosalía Begoña Gutiérrez Ize.

## Resumen

| Prueba (24 nov, robot levantado y sin carga) | Resultado |
|---|---|
| Latencia de comando a motores activos (n=20) | 97 ± 20 ms (55–145) |
| Paro tras comando en cero (n=10) | 0.27 ± 0.03 s |
| Paro por pérdida de comandos (n=10) | 0.50 ± 0.02 s |
| Paro de emergencia (n=5) | 0.11 ± 0.03 s |
| Error de velocidad de rueda a 0.10–0.20 m/s | 1.3 % medio, 3.5 % máx. |
| Error de velocidad de rueda a 0.05 m/s | 3.4 % medio, 8.1 % máx. |
| Encoders a 50 Hz durante 10 min | 29 866 mensajes (99.6 %; 99.96 % sin las pausas del diagnóstico) |
| IMU a 10 Hz durante 10 min | 5974 mensajes (99.6 %) |
| Ping NUC–tarjeta (3000) | 0 pérdidas; 2.7 ms medio |
| Deriva del rumbo del EKF en reposo, 10 min | 0.95° |
| Reinicio de la tarjeta | Corte de 22.8 s; pose inválida a los 0.6 s; válida 1.4 s después de volver |

## Gráficas

Generadas con [`graficas/graficas.py`](graficas/graficas.py) directamente de los CSV de `datos_crudos/`:

```bash
python3 graficas/graficas.py datos_crudos graficas
```

| Latencia y paros | Error por rueda | Reinicio de la tarjeta |
|---|---|---|
| ![](graficas/fig_banco_tiempos.png) | ![](graficas/fig_seguimiento.png) | ![](graficas/fig_reinicio_ekf.png) |

La gráfica del error por rueda usa los valores corregidos de `RESULTADOS.md`; el `resumen.json` de la prueba `seguimiento` tiene un error de cálculo que ahí se explica.

## Contenido

| Carpeta o archivo | Qué hay |
|---|---|
| `RESULTADOS.md` | Cómo se hizo cada prueba y sus números |
| `scripts/pruebas_banco.py` | Latencia, seguimiento, paro, watchdog y paro de emergencia, conectándose directo a la tarjeta por MQTT |
| `scripts/pruebas_piso.py` | Pruebas en el piso a través de `motion_safety_gate` (preparado, no se llegó a usar) |
| `scripts/exportar_bag.py` | Convierte un rosbag2 en un CSV por tópico |
| `scripts/GUIA_sesion_pruebas.md` | Orden y comandos de la sesión de pruebas |
| `datos_crudos/2026-11-24_banco_y_comunicacion_v2/` | Cada prueba de banco con `mensajes.csv`, `ensayos.csv` y `resumen.json`; telemetría y ping de 10 min |
| `datos_crudos/2026-11-24_ekf_reposo_10min/` | EKF con el robot quieto 10 min |
| `datos_crudos/2026-11-24_ekf_reinicio_v3/` | Reinicio de la tarjeta con la localización corriendo |
| `datos_crudos/2026-11-22_comunicacion_v1_motores_apagados/` | Primera prueba de comunicación, de donde salieron los cambios al firmware |
| `datos_crudos/2026-11-10_ekf_perdida_sensores/` | EKF ante pérdida de sensores (configuración anterior) |
| `logs_UART_y_ROS/` | Consola UART del firmware y salidas de ROS 2 de esas sesiones |
| `graficas/` | Script y figuras usadas en el reporte |

Las contraseñas MQTT nunca se escribieron en los scripts ni en los logs: se leen con `read -s` o de variables de entorno.
