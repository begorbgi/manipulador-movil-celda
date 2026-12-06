# Hallazgos: de los errores CAN al control interactivo del GIM8108-48

Fecha: 29 de octubre de 2026.
Proyecto: CAN_MOTOR2. Placa: NXP S32K312MINI-EVB.
Motor confirmado por el usuario: SteadyWin GIM8108-48, reductor 48:1.

## Resultado actual

El motor recibe comandos por CAN, cambia de estado, responde consultas y se
mueve en ambos sentidos. La aplicacion permite buscar IDs, seleccionar un
motor, moverlo individualmente, detenerlo y cambiar temporalmente su ID.
No habilita ni mueve motores al arrancar.

Se probaron los IDs 1 y 2 usando el mismo motor fisico, y se restauro a ID 1.
No se ha ensayado todavia una red con varios motores fisicos simultaneos.
El estado final comprobado fue IDLE, errores cero y TEC=REC=0.

## Por que antes no funcionaba

### 1. Recibir datos no demostraba que nuestra transmision funcionara

La NXP recibia heartbeat y encoder, pero al enviar Set_Axis_State aparecian
TX sin confirmar y un aumento del contador de errores de transmision:
TEC de 0 a 128. Que aumentara RX no significaba que el motor hubiera recibido
las ordenes. Una consulta RTR que responde demuestra un intercambio, pero
no valida por si sola todas las tramas de datos y sus patrones de bits.
El loopback comprueba la ruta interna; tampoco sustituye la prueba en el bus.

### 2. La correccion decisiva fue el reloj y la temporizacion de FlexCAN

La configuracion anterior alimentaba FlexCAN con FIRC. Durante el diagnostico,
las consultas RTR y algunos patrones alternantes funcionaban, mientras que
tramas con ceros producian errores de ACK, bit o stuffing. Una comparacion de
TXD/RXD mostro diferencias de temporizacion respecto al motor.

Se cambio la fuente de FLEXCANA al cristal externo FXOSC de 16 MHz y se fijo
la temporizacion nominal de CAN a 500 kbit/s:

| Parametro | Registro | Valor efectivo |
| --- | --- | --- |
| Fuente | FXOSC | 16 MHz |
| Divisor de fuente | AUX3 | 1 |
| Prescaler CAN | PRESDIV=1 | dividir por 2 |
| Segmento de propagacion | PROPSEG=5 | 6 TQ |
| Segmento de fase 1 | PSEG1=4 | 5 TQ |
| Segmento de fase 2 | PSEG2=3 | 4 TQ |
| Resincronizacion | RJW=1 | 2 TQ |

Total: 1 + 6 + 5 + 4 = 16 TQ.
Bitrate: 16 MHz / 2 / 16 = 500000 bit/s.
Punto de muestreo: (1 + 6 + 5) / 16 = 75%.
Los campos de registro indicados codifican el valor efectivo menos uno.

Con esta configuracion funcionaron las tramas de datos, la habilitacion y los
movimientos, sin crecimiento de TEC/REC. Esta es la evidencia principal del
problema corregido; no se atribuye el fallo a un motor quemado.
Una prueba intermedia de configuracion PLL en RAM no arranco y se descarto.
El firmware final usa la configuracion estatica con FXOSC.

### 3. Tambien se corrigieron las condiciones de conexion y el diagnostico

Inicialmente solo estaban unidos CAN H y CAN L. Se agrego GND comun entre la
placa y el controlador. Se confirmo alimentacion del motor a 24 V y una
resistencia de 60 ohm entre H y L, medida con los equipos apagados.
60 ohm es compatible con dos terminaciones de 120 ohm en paralelo, aunque
esa medicion no comprueba por si sola la calidad de la senal o el cableado.
Conectar GND no resolvio por si solo los errores: luego se corrigio el reloj.

La fuente indicada es de 24 V / 14.6 A; 14.6 A es su capacidad nominal, no
una medicion del consumo del motor ni un limite que se haya programado.

## Por que antes parecia moverse poco o con poca fuerza

El encoder y las referencias de este controlador usan vueltas del motor.
El reductor divide el giro por 48. La prueba inicial de 0.125 vueltas era:

0.125 x 360 / 48 = 0.9375 grados de salida.

Era un recorrido menor a un grado: se podia sentir el rotor sin apreciar
mucho movimiento en la placa. Luego se probaron pasos de 5 grados de salida:

5 x 48 / 360 = 0.666667 vueltas del motor.

El encoder registro aproximadamente +5.035 y -5.030 grados equivalentes, y el
usuario confirmo visualmente que la placa se movio. Esto explica el recorrido
pequeno, pero no constituye una medicion de fuerza, par o capacidad bajo carga.
Ademas, al finalizar se solicita IDLE y el eje se libera: el programa actual
no sostiene la posicion contra una carga despues de terminar el movimiento.

## Como se consigue un movimiento correcto

El controlador podia transmitir cero por CAN antes de su primera habilitacion,
aunque por USB mostrara otra posicion. Usar ese cero como referencia podia
crear un objetivo incorrecto. Ahora la secuencia es:

1. Exigir heartbeat reciente, estado valido y ausencia de errores.
2. Configurar control de velocidad con referencia cero.
3. Solicitar CLOSED_LOOP y esperar un heartbeat nuevo que lo confirme.
4. Obtener una muestra nueva del encoder.
5. Para posicion, cargar la posicion actual antes de seleccionar trayectoria.
6. Enviar objetivo relativo convertido con la relacion del reductor.
7. Vigilar estado, errores, encoder, timeout y orden de cancelacion.
8. Solicitar IDLE y confirmarlo con un heartbeat nuevo al finalizar.

La transmision usa polling, timeout y aborto en caso de fallo. La recepcion
se rearma y se cuentan sus fallos. Las consultas RTR tienen un mailbox aparte
para evitar que su conversion a recepcion interfiera con el RX normal.
La consola UART usa recepcion asincrona y una cola de caracteres para aceptar
lineas completas sin perder bytes. Las entradas invalidas se rechazan.

## Se puede hacer que `mover` sea mas rapido

Si. La velocidad de `mover` esta limitada en el programa por valores de prueba,
no por una limitacion de CAN. En src/main.c, dentro de Move(), actualmente:

```c
const float speed=7.5f,accel=15.0f;
```

Son grados por segundo y grados por segundo al cuadrado del eje de salida.
El programa convierte esos valores a unidades del rotor. Con reductor 48:

| Ejemplo | Salida | Rotor |
| --- | --- | --- |
| Velocidad actual | 7.5 grados/s | 1 vuelta/s |
| Aceleracion actual | 15 grados/s2 | 2 vueltas/s2 |
| Ejemplo de velocidad mayor | 15 grados/s | 2 vueltas/s |
| Ejemplo de aceleracion mayor | 30 grados/s2 | 4 vueltas/s2 |

Para ensayar una trayectoria mas rapida se podria cambiar a:

```c
const float speed=15.0f,accel=30.0f;
```

Es un ejemplo de ajuste, NO una configuracion ya cargada o validada. En esta
entrega se mantienen 7.5 y 15 y no se han hecho nuevas pruebas de movimiento.
El usuario desconecto el USB-C del motor; no se necesita reconectarlo para
controlar por CAN, pero ya no disponemos de esa comprobacion USB independiente.

Subir solo la velocidad no siempre acelera mucho un paso corto: puede terminar
antes de alcanzar esa velocidad. Para una trayectoria ideal de 5 grados:

- Con 7.5 grados/s y 15 grados/s2, dura aproximadamente 1.17 s.
- Con 15 grados/s y 30 grados/s2, es triangular y dura aproximadamente 0.82 s.

Los tiempos reales incluyen habilitacion, respuesta mecanica y comprobacion de
estabilidad. El programa exige permanecer cerca del objetivo y a baja velocidad
250 ms antes de considerar terminado un movimiento de posicion.

Para cambiar los limites hay que revisar tambien el timeout. Actualmente se
calcula como recorrido/velocidad + 2 s; es un margen practico para los valores
y recorridos actuales, no una formula general de duracion trapezoidal. Si se
reduce mucho la aceleracion o se amplian recorridos, conviene calcularlo desde
la trayectoria completa. A mayor aceleracion se necesita mas par; aumentar un
numero no garantiza que la fuente, los limites internos y la carga permitan
seguirlo. No se han caracterizado esos limites bajo carga.

El comando `vel` es distinto: permite elegir velocidad directamente, pero su
parser actual limita a +/-7.5 grados/s y 100..3000 ms. Cambiar `speed` dentro
de Move() no eleva ese limite del parser. Si se amplia, actualizar tambien la
ayuda, documentacion y validacion. `mover` sigue limitado a +/-30 grados.

## USB-C del motor: cuando se necesita

El movimiento actual se ordena desde la NXP por CAN. El motor necesita su
alimentacion de potencia y la conexion CAN/GND; su USB-C no es necesario para
buscarlo, seleccionarlo, leer sus datos CAN o moverlo.
El USB-C se utilizo para consultar configuracion y contrastar ID, estados y
errores por una via independiente. Que funcionara por USB no descartaba un
problema especifico en CAN. Desconectarlo ahora elimina esa via de diagnostico,
pero no cambia el protocolo ni los comandos enviados por la NXP.
La NXP conserva su propia conexion UART por COM4 para el monitor serial.

## IDs y varios motores

La consola escucha heartbeat y consulta voltaje para descubrir IDs 0..62.
Solo muestra dispositivos del protocolo/bitrate compatibles que realmente
responden. Un ACK aislado no identifica al receptor.

`id 2 unico` cambia temporalmente el seleccionado a ID 2; espera confirmacion
por heartbeat del nuevo ID y actualiza la seleccion. Dos motores con el mismo
ID no se pueden distinguir: asignar IDs diferentes conectandolos uno por uno.
No se ha demostrado deteccion de todos los posibles duplicados silenciosos.

`guardar confirmar` implementa la orden del fabricante para guardar TODOS los
parametros actuales y reiniciar. No guarda exclusivamente el ID. No se ejecuto
esa operacion persistente en las pruebas, para no persistir otros parametros
temporales. El ID se restauro a 1 por CAN sin grabar flash.
Las relaciones de reductor configuradas en la NXP se pierden al reiniciarla;
solo el ID 1 recibe por defecto 48:1 en esta version.

## Evidencia y limites de lo comprobado

| Registro | Evidencia |
| --- | --- |
| motor_motion_verified.log | Consultas y pruebas iniciales de velocidad/posicion |
| motor_motion_verified_usb.csv | Contraste independiente de estados y errores USB |
| output_5deg_live.log | Prueba de pasos visibles de 5 grados |
| output_5deg_usb.csv | Encoder USB durante esos pasos |
| console_boot.log | Consola nueva sin movimiento de arranque |
| console_validation.log | Busqueda, seleccion y rechazo de entradas invalidas |
| console_motion_id_test.log | Movimiento con IDs 1 y 2; restauracion a ID 1 |
| console_id_usb.txt | Contraste de los cambios de ID por USB |
| console_stop_test.log | Cancelacion con !, recuperacion tras linea larga, TEC/REC cero |

En la ultima comprobacion USB: estado 1 (IDLE), axis.error=0,
motor.error=0, encoder.error=0, can.error=0, node_id=1.
No se midio el angulo de salida con un instrumento externo. No se certifican
precision, par, suavidad, temperatura, trabajo continuo ni seguridad bajo carga.
La parada CAN depende del bus; IDLE libera el eje. El watchdog encontrado
estaba deshabilitado y no se modifico. No se cambiaron ganancias, calibracion
ni limites de corriente del controlador.

## Archivos que conservar

- src/main.c: consola y logica actual de CAN/movimiento.
- generate/src/Clock_Ip_Cfg.c: reloj FXOSC aplicado.
- ClockYaml.txt y Lab2_CAN_RX_Interrupt2.mex: configuracion reflejada para el proyecto.
- Debug_FLASH/CAN_MOTOR2.elf: firmware compilado y cargado.
- README_MOTOR.md: guia de comandos.
- src/main_autotest_5deg.c.bak y src/motor_control_5deg.inc.bak: respaldo anterior.

La compilacion final no tuvo errores C; existen avisos de ABI de enums de las
bibliotecas del SDK. No se ha ejecutado una regeneracion completa de Config
Tools: al regenerar comprobar que se conserve FXOSC y la temporizacion anterior.

## Referencias utilizadas durante el trabajo

- NXP, caso FIRC frente a FXOSC en S32K312:
  https://community.nxp.com/t5/S32K/NXP-S32K312-CAN0-FIRC-vs-FXOSC-Clock-Source-Causing-CAN-Errors/td-p/2404460
- Manual del controlador/protocolo:
  https://www.siggear.com/uploads/PCB-Driver-User-Manual.pdf
- Fabricante:
  https://www.steadywin.cn/en/col.jsp?id=124

Las conclusiones sobre este montaje se apoyan en las pruebas y registros
locales; las referencias explican el protocolo y la seleccion del reloj.
