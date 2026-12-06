# Lectura directa del controlador GIM8108-48 por USB COM16

Solo consultas ASCII r <propiedad>. Sin habilitacion, movimiento,
calibracion, escritura de parametros, guardado ni reinicio del motor.
Datos completos en motor_usb_config_readonly.txt.

## Identificacion y salud reportada

- Hardware 3.11, variante 4; firmware 0.6.0.
- Tension medida por controlador: 24.340395 V.
- Estado axis0.current_state = 1 (IDLE).
- axis0.error, motor.error, encoder.error, controller.error, can.error = 0.
- motor.is_calibrated = 1; encoder.is_ready = 1.
- motor/encoder pre_calibrated = 1.
- Temperatura driver ~35.49 C; sensor motor ~28.43 C.

## CAN

- can.config.baud_rate = 500000.
- can.config.protocol = 1.
- axis0.config.can.node_id = 1; is_extended = 0.
- Heartbeat 100 ms; encoder 10 ms; bus_vi_rate_ms = 0.
- can.config.enable_r120 = 1; r120_gpio_num = 5.
- config.enable_can_a = 1.
- Los nombres habituales de contadores CAN consultados devolvieron invalid
  property; este firmware no los expone mediante esos nombres. No son ceros.

## Control y parametros relevantes

- Control velocity (2), input passthrough (1).
- input_pos, input_vel, input_torque = 0.
- pos_gain=20, vel_gain=0.1, vel_integrator_gain=1.
- vel_limit=30 rev/s; trayectoria vel=100, accel=20, decel=20.
- current_lim=60 A; requested_current_range=60 A.
- calibration_current=2 A; pole_pairs=21.
- torque_constant=0.43; phase_resistance=0.460148 ohm;
  phase_inductance=0.000170 H. No se juzgaron correctos por simple comparacion
  con resistencias entre fases o torque del eje de salida del catalogo.
- Encoder mode=260, cpr=16384, direction=-1, bandwidth=500.
- Watchdog deshabilitado; arranque en CLOSED_LOOP deshabilitado.
- Protecciones DC: subtension 15 V, sobretension 64.200005 V.
- dc_max_positive_current=15 A; dc_max_negative_current=-10 A.
- Resistencia de frenado deshabilitada.

## Interpretacion

CAN coincide con el host S32K312 (500 kbit/s, nodo 1, estandar).
No hay error activo reportado ni calibracion pendiente reportada.
El limite configurado de corriente de motor no es bajo; no se aumento.
La corriente de motor/fase no debe confundirse con corriente DC de la fuente.
Un estado IDLE sin errores no comprueba por si solo bobinas ni etapa de potencia.
No se encontro en esta lectura una configuracion que explique por si sola
el fallo anterior dependiente del patron de bits en tramas de datos CAN.
Siguiente prueba: NXP y USB del controlador conectados simultaneamente para
comparar transmision CAN con estado/errores leidos por USB; confirmar enlace
fisico con instrumentacion si persiste dependencia de datos 00 vs 55.
