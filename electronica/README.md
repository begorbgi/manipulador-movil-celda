# Electrónica del AMR

Esta carpeta documenta cómo está conectada la base móvil: la alimentación, los controladores de motor, los sensores, el paro de emergencia y la red. La foto original del diagrama está en `diagrama_alimentacion_pizarron.png` y su transcripción literal en `LEEME.md`.

Responsable: Rosalía Begoña Gutiérrez Ize.

En esta documentación, *Tlaloc* es la tarjeta NXP S32K344 que controla la base; el robot completo se llama simplemente AMR.

![Diagrama del pizarrón](diagrama_alimentacion_pizarron.png)

## 1. Diagrama de bloques

```mermaid
flowchart LR
  BAT["Batería LiPo 6S"] --> F40["Fusible 40 A"] --> AS["Antichispa"] --> BOR["Bornera de distribución"]
  BOR -->|B+| RC1["RoboClaw 128 (0x80)<br/>ruedas delanteras"]
  BOR -->|B+| RC2["RoboClaw 129 (0x81)<br/>ruedas traseras"]
  BOR --> F5["Fusible 5 A"] --> CNUC["Convertidor"] --> NUC["Intel NUC"]
  BOR --> F2["Fusible 2 A"] --> RED["Reductor 24→5 V"] --> ENC["4 encoders Omron"]
  BOR --> F1["Fusible 1 A"] --> DIV["Divisor 100k/10k"] -->|PTA13, J4 pin 5| MCU["NXP S32K344"]
  BOR -->|24 V, fusible 1 A| ARM["Brazo 4 GDL"]
  NUC -->|USB: alimentación y consola| MCU
  MCU -->|I2C PTC6/PTC7, 3.3 V| IMU["IMU MPU6500"]
  ENC --> MCU
  MCU -->|UART| RC1
  MCU -->|UART| RC2
  NUC <-->|Ethernet 192.168.50.0/24, MQTT| MCU
  EST["Paro de emergencia"] -->|contacto NA a S3| RC1
  EST -->|contacto NA a S3| RC2
  EST -->|contacto NC a PTE23, J5 pin 9| MCU
```

Todas las tierras son comunes: divisor, reductor, convertidor de la NUC, B− de las RoboClaw y GND de la tarjeta.

## 2. Alimentación

| Rama | Protección | Carga |
|---|---|---|
| Entrada | Fusible de 40 A y antichispa | Toda la base |
| RoboClaw 128 y 129 | Fusible de 40 A de la entrada | 4 motorreductores CHP-42GP-775-ABHL (49:1) |
| NUC | Fusible de 5 A | Convertidor de la NUC |
| Encoders | Fusible de 2 A | Reductor de 24 a 5 V para los 4 Omron |
| Medición de batería | Fusible de 1 A | Divisor 100 kΩ / 10 kΩ hacia el ADC |
| Brazo | Fusible de 1 A (reportado) | Brazo de 4 GDL a 24 V |

La tarjeta S32K344 se alimenta por USB desde la NUC, y la IMU se alimenta desde la tarjeta.

## 3. Motores y controladores

- Dos RoboClaw, cada una con dos motores (M1 y M2), configuradas con Motion Studio.
- Las velocidades máximas (QPPS) se obtuvieron con autoajuste, con el robot armado. En las ruedas traseras resultaron de 8250 y 9240.
- Las aceleraciones se ajustaron para que Nav2 pudiera seguir sus propios comandos.
- *Serial timeout* de unos 0.5 s: si la tarjeta deja de mandar referencias, las RoboClaw detienen los motores aunque el firmware falle.
- Cada motor entrega 4270 cuentas por vuelta. La transmisión tiene una reducción de poleas 32/25 (1.28:1).
- El firmware manda referencias cada 50 ms. Si una RoboClaw no responde en 300 ms, el firmware entra en falla.

## 4. Encoders Omron

- Cuatro encoders Omron de 2000 cuentas por vuelta, alimentados a 5 V por el reductor.
- Orden original: FL → OMRON1, FR → OMRON2, RL → OMRON3, RR → OMRON4.
- El 26 de noviembre se volteó el robot para dejar las ruedas en X y los encoders se reasignaron por posición en el firmware (v29): `FL=idx1(-1) FR=idx0(+1) RL=idx3(-1) RR=idx2(+1)`.
- La rueda trasera izquierda se identificó girándola a mano y viendo qué contador cambiaba (`../pruebas/logs_UART_y_ROS/2026-11-24_encoders_indice_rueda_trasera_izq.txt`).

## 5. IMU MPU6500

- Montada plana, con cables cortos.
- NCS a 3.3 V (modo I2C) y AD0 a GND.
- I2C compartido en PTC6/PTC7, con *pull-ups* de entre 1.5 y 10 kΩ en total.
- El firmware la reconfigura si deja de responder (v28).
- Sesgo medido del giroscopio en reposo: σ ≈ 0.0022 rad/s; ver `../pruebas/RESULTADOS.md`.

## 6. Paro de emergencia

El botón tiene dos contactos. No se usa relé.

| Contacto | Conexión | Función |
|---|---|---|
| NA | S3 de las RoboClaw ↔ GND de las RoboClaw | Detiene los motores por hardware, sin pasar por software |
| NC | PTE23 de la tarjeta (J5 pin 9) ↔ GND | El firmware lo lee con antirrebote de 20 ms y lo publica en `tlaloc/status` |

El firmware arranca en paro y solo lo libera después de leer el pin. En ROS 2, `motion_safety_gate` bloquea los comandos mientras el paro esté activo o su estado tenga más de 3 s. Medido en banco: el robot se detiene 0.11 ± 0.03 s después de que la NUC recibe el estado de paro.

## 7. Medición de batería (pendiente)

El divisor de 100 kΩ / 10 kΩ hacia el ADC (PTA13, J4 pin 5) sustituyó a un INA226. **La lectura todavía no es válida:** el ADC se satura y marca unos 37 V aparentes, lo que indica que falta la resistencia inferior (10 kΩ) o la tierra del divisor.

Mientras se corrige, el firmware v32 usa como respaldo el voltaje que mide la RoboClaw (unos 25.1 V) y publica de dónde viene el dato:

| Campo de `tlaloc/status` | Significado |
|---|---|
| `batt_src` | `adc`, `roboclaw` o `ninguna` |
| `batt_mV` | Voltaje usado |
| `batt_rc_mV` | Voltaje medido por la RoboClaw |
| `batt_adc_inst_mV` | Última conversión del ADC, aunque esté fuera de rango (0 = el ADC no convierte) |

## 8. Red y conexiones USB

| Equipo | Conexión | Dirección |
|---|---|---|
| NUC | Ethernet, broker Mosquitto | 192.168.50.122 |
| Tarjeta S32K344 | Ethernet, cliente MQTT sobre lwIP | 192.168.50.200 |
| Brazo (S32K312) | USB a la NUC (P&E Multilink) | `/dev/ttyACM0` |
| Cámara Logitech Brio 100 | USB directo a la NUC | — |
| RPLidar A1 | USB a la NUC | `/dev/ttyUSB0` |

La cámara va directa a la NUC porque a través de un concentrador USB se desconectaba. La posición del LiDAR respecto a `base_link` se midió en el robot y está en el URDF (`tlaloc_ws/src/tlaloc_bringup`).

## 9. Pendientes

- Corregir el divisor de la batería (resistencia inferior o tierra).
- Terminar la tabla de pines para pasar el cableado a una tarjeta impresa.
- No hay fotos del cableado interno; este documento y el diagrama del pizarrón son la referencia.
