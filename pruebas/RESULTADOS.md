# Resultados de las pruebas y cómo se obtuvieron

Todas las pruebas se hicieron con el robot **levantado** (ruedas al aire) y **sin carga**, salvo que se indique otra cosa.
Las horas son de Ciudad de México.

## 24 nov 2026 · Pruebas en banco (firmware v31)
Script: `scripts/pruebas_banco.py`. Se conecta directo a la Tlaloc por MQTT con el usuario `nuc`, sin pasar por ROS. Pone su propio timestamp a cada mensaje con el reloj de la NUC.
Datos: `datos_crudos/2026-11-24_banco_y_comunicacion_v2/pruebas_banco/<prueba>_<fecha>/`, con `mensajes.csv` (todo lo crudo), `ensayos.csv` y `resumen.json`.

| Prueba | Cómo se hizo | Resultado |
|---|---|---|
| `latencia` (n=20) | Tiempo desde que se publica un comando distinto de cero hasta recibir `motor_active=true` en `tlaloc/status` | 97 ± 20 ms; mín. 55, máx. 145; 16 de 20 entre 87 y 101 ms |
| `seguimiento` (2 corridas × 4 velocidades × 4 ruedas) | Cada velocidad se mantuvo 4 s. El error se calcula con la **diferencia total de cuentas en los últimos 2 s** | 0.10–0.20 m/s: \|e\| 1.3% medio, 3.5% máx.; 0.05 m/s: 3.4% medio, 8.1% máx. |
| `paro` (n=10) | Comando cero y luego el instante en que las 4 cuentas dejan de cambiar | 0.27 ± 0.03 s |
| `watchdog` (n=10) | Se dejan de mandar comandos; la Tlaloc los da por caducados a los 300 ms | 0.50 ± 0.02 s |
| `estop` (n=5) | Una persona presiona el paro; se mide desde que llega `estop=true` | 0.11 ± 0.03 s (una corrida anterior incompleta dio 0.059 s) |

**Ojo:** el `resumen.json` de `seguimiento` dice que el error medio fue 23% y 6.8%. **Esos valores están mal**: el script promediaba Δcuentas/Δt de cada intervalo, y cuando llegaban dos mensajes con 1 ms de diferencia, la velocidad salía enorme. Los valores correctos son los de la tabla, recalculados con el método de la diferencia total sobre `mensajes.csv`.

Errores corregidos por rueda (%), corrida 1 / corrida 2:

| vx | FL (0) | FR (1) | RL (2) | RR (3) |
|---|---|---|---|---|
| 0.05 | 1.9 / 3.7 | 2.2 / 1.4 | −7.2 / −8.1 | −1.1 / −1.6 |
| 0.10 | 1.9 / 1.2 | −0.1 / 2.4 | −3.5 / 0.4 | −0.1 / −0.6 |
| 0.15 | 0.8 / 2.1 | 0.9 / 0.4 | 1.3 / 1.4 | 1.1 / 1.0 |
| 0.20 | 1.1 / 2.8 | 1.3 / 2.7 | 0.6 / 1.9 | 0.2 / 1.9 |

El índice 2 es la rueda trasera izquierda. Se confirmó girándola a mano y viendo qué contador cambiaba (`logs_UART_y_ROS/2026-11-24_encoders_indice_rueda_trasera_izq.txt`).

## 24 nov 2026 · Comunicación de 10 min (se corrió al mismo tiempo que las pruebas de motores)
Datos: `datos_crudos/2026-11-24_banco_y_comunicacion_v2/comunicacion_10min/`.
- **Encoders:** 29 866 mensajes, el 99.6% de las ranuras de 50 Hz. Hubo 20 pausas de ~140 ms, una cada 30 s, causadas por el diagnóstico por UART; sin contarlas, llegó el 99.96%.
- **IMU:** 5974 mensajes, el 99.6% de las ranuras de 10 Hz.
- **Retardo extra respecto al mínimo** (quitando la deriva entre los relojes): mediana 4.4 ms, p95 20.8 ms, p99 42.3 ms, máx. 157 ms.
- **Ping:** 3000/3000 sin pérdida; RTT promedio 2.7 ms y máximo 131 ms. El archivo se sobrescribió, así que estos datos salen del resumen que se copió de la terminal.

## 22 nov 2026 · Comunicación v1 (motores apagados, diagnóstico cada 5 s)
Datos: `datos_crudos/2026-11-22_comunicacion_v1_motores_apagados/`.
- **Encoders:** 23 399 mensajes a 40 Hz efectivos (intervalos alternados de 20 y 30 ms), 0 pérdidas en el transporte y 120 pausas de ~150 ms (una cada 5 s).
- **Ping:** 3000/3000; RTT 0.199/6.904/122.236 ms (mín./prom./máx.).
- **Deriva entre relojes MCU y NUC:** −21.6 ppm.
- De esta prueba salieron los dos arreglos del firmware: el diagnóstico pasó a cada 30 s y la publicación de encoders a un periodo fijo.

## 22 nov 2026 · Seguridad del broker (TLS + ACL)
Pasos en `../seguridad_mqtt_tls/LEEME.md`. Las 5 pruebas pasaron:
- a) TLS con credenciales correctas: publica y recibe.
- b) Sin credenciales: `not authorised`.
- c) Sin TLS en el puerto 8883: `Protocol error`.
- d) El usuario `celda` publica en `tlaloc/cmd_vel` y el mensaje no llega.
- e) La Tlaloc se conecta con su propio usuario.

## 24 nov 2026 · EKF
- **Signo de la IMU:** al girar a mano a la izquierda, wz salió positivo (0.13–0.34 rad/s, ~55° en total). En reposo, σ ≈ 0.0025 rad/s.
- **Reposo de 10 min** (`datos_crudos/2026-11-24_ekf_reposo_10min/`): deriva de orientación de 0.95° (pendiente ≈ 0.06–0.1°/min). La posición se quedó en 0, la localización fue válida todo el tiempo y no hubo huecos. Sesgo medio de wz: 2.8×10⁻⁵ rad/s; σ: 0.0022 rad/s.
- **Reinicio de la Tlaloc con el botón RESET** (`datos_crudos/2026-11-24_ekf_reinicio_v3/` y el log `2026-11-24_launch_localizacion_reinicio_v3.txt`):
  - Los datos se cortaron 22.8 s.
  - La localización se declaró inválida 0.6 s después del último dato.
  - Al volver, se detectó el `boot_id` nuevo y la localización fue válida 1.4 s después.
  - Durante el corte, el EKF extrapoló un wz de 2.5×10⁻³ rad/s: la orientación derivó 3.3° y saltó 2.9° de regreso al recuperarse. La posición se quedó en 0.
  - La corrida v2 está incompleta: se detuvo antes de que la Tlaloc se reconectara.

## 10 nov 2026 · EKF ante pérdida de sensores (configuración anterior)
Datos: `datos_crudos/2026-11-10_ekf_perdida_sensores/`.
- Los datos de la Tlaloc se cortaron a los 42.4 s y no regresaron.
- El supervisor declaró la localización inválida 0.55 s después.
- El EKF siguió publicando y su posición derivó **6.4 m en 97 s**. `motion_state` se mantuvo `BLOCKED` todo el tiempo.
- En esa grabación, la IMU daba ceros con covarianza de relleno (0.01): era de antes de tener la IMU real.

## Scripts
- `pruebas_banco.py`: latencia, seguimiento, paro, watchdog y estop. Ver el aviso del cálculo de seguimiento arriba.
- `pruebas_piso.py`: recto, lateral y giro en el piso, pasando por el `motion_safety_gate`. **No se llegó a usar.**
- `exportar_bag.py`: convierte un rosbag2 (mcap o db3) en un CSV por tópico.
- `GUIA_sesion_pruebas.md`: orden y comandos de la sesión completa.
