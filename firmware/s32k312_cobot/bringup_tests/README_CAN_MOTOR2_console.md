# Consola interactiva CAN_MOTOR2

Firmware para S32K312MINI-EVB y motores SteadyWin compatibles con este CANSimple.
El programa ya esta compilado, cargado y probado. No mueve ni habilita motores
al arrancar. El codigo actual de la aplicacion esta en src/main.c;
src/motor_control.inc es una referencia anterior y ya no se incluye.

## Monitor serial

COM4, 115200 baudios, 8 bits, sin paridad, 1 bit de parada, sin control de flujo.
Cada comando termina con Enter (CR, LF o CRLF). Usar punto decimal.
El firmware hace eco: desactivar eco local en el monitor para evitar duplicados.
Cerrar otras aplicaciones que ocupen COM4.

Ejemplo con el GIM8108-48 conectado:

```
buscar
usar 1
estado
mover 5
mover -5
```

Los angulos son del eje de SALIDA. Cada movimiento es relativo a su posicion
actual y termina en IDLE: libera el eje, no mantiene la posicion bajo carga.
Para el ID 1 se precarga la relacion 48:1 del motor probado. Para otros motores
seleccionar su ID y configurar `reductor 48` (o su relacion real) antes de mover.
La relacion se conserva solo en RAM de la NXP; no modifica el controlador.

## Comandos

| Comando | Funcion |
| --- | --- |
| ayuda | Mostrar ayuda |
| buscar | Escuchar heartbeat y consultar voltaje a IDs 0..62 |
| lista | Mostrar motores observados y seleccion actual |
| usar 1 | Seleccionar ID 1; exige datos recientes |
| estado | Estado, errores, encoder y voltaje del seleccionado |
| reductor 48 | Relacion motor/salida de 1 a 200 |
| mover 5 | Mover +5 grados de salida; admite -30 a +30, excepto cero |
| vel 2 1000 | +2 grados/s de salida durante 1000 ms |
| parar | Solicitar IDLE al seleccionado |
| parar todos | Solicitar IDLE a todos los IDs observados |
| ! | Cancelar y solicitar IDLE sin Enter; ESC tambien funciona |
| id 2 unico | Cambiar temporalmente el ID seleccionado a 2 |
| guardar confirmar | Guardar TODA la configuracion actual y reiniciar ese controlador |
| bus | Mostrar RX, fallos de rearme, ESR, TEC y REC |
| recuperar | Reiniciar FlexCAN local y borrar observaciones; no reinicia los motores |

Velocidad limitada a +/-7.5 grados/s, duracion de 100 a 3000 ms.
Posicion usa trayectoria de 7.5 grados/s y 15 grados/s2, convertida con la
relacion elegida. Durante una operacion se aceptan `parar` y `!`.
Se comprueban datos recientes, errores y confirmaciones de estado. Una TX
aceptada o un ACK aislado no se presentan como descubrimiento de un motor.
La parada CAN depende de que la comunicacion funcione; no sustituye un corte
fisico. El watchdog del controlador encontrado estaba deshabilitado.

## Varios motores y cambio de ID

Todos necesitan CAN a 500 kbit/s, CAN clasico con identificadores estandar,
protocolo compatible, GND comun y terminacion correcta en los extremos.
La busqueda tarda unos segundos y no habilita los ejes. Detecta respuestas o
heartbeat reales; no enumera dispositivos de otros protocolos o baudios.

Si dos motores tienen el mismo ID, no se pueden distinguir por este protocolo.
Conectar inicialmente uno por uno para asignar identificadores distintos.
`unico` afirma que el motor seleccionado es el unico con su ID. Se rechaza un
ID destino ya observado o que responde a la consulta. Esto no garantiza detectar
un dispositivo desconectado, silencioso o un duplicado del ID actual.
Se admiten IDs 0..62; 63 queda reservado.

Ejemplo para asignar ID 2 a un motor actualmente en 1:

```
buscar
usar 1
id 2 unico
estado
```

El cambio se confirma por un heartbeat del ID nuevo y la seleccion cambia a 2.
La relacion local tambien se copia. Es temporal hasta guardar:

```
guardar confirmar
```

ATENCION: segun el protocolo del fabricante, esta orden guarda TODOS los
parametros actuales, no solamente el ID, y reinicia el controlador. Revisar la
configuracion antes de usarla. Esta operacion persistente no se ejecuto en las
pruebas. Despues de reiniciar la NXP, usar `buscar`, `usar 2` y `reductor 48`.

## Verificacion realizada en hardware

Un GIM8108-48 a 24 V, USB COM16, CAN con GND comun y 60 ohm de terminacion:

- Arranque sin movimiento y recepcion de comandos completos por UART.
- Busqueda, seleccion y consulta de estado/voltaje (~24.3 V).
- Rechazo de IDs ausentes, argumentos invalidos, NaN y angulos fuera de rango.
- Movimientos +1/-1 grados con ID 1 y despues con ID 2.
- Cambio temporal 1 -> 2 -> 1 confirmado por CAN y por USB.
- Cancelacion con `!` durante velocidad: IDLE confirmado.
- Linea demasiado larga descartada completa; consola funcional despues.
- Estado final ID 1, IDLE, errores de eje/motor/encoder/CAN cero; TEC=REC=0.

Registros: console_boot.log, console_validation.log,
console_motion_id_test.log, console_id_usb.txt y console_stop_test.log.
Solo habia un motor fisico: falta comprobar varios controladores simultaneos.
Las pruebas no certifican precision ni comportamiento bajo carga. Los angulos
de salida se calculan desde el encoder del rotor y la relacion del reductor.
El firmware no cambia calibracion, ganancias ni limites de corriente.

## Reloj CAN y compilacion

Se conserva la correccion probada: FLEXCANA desde FXOSC a 16 MHz, divisor 1.
InitCan aplica PRESDIV=1, PROPSEG=5, PSEG1=4, PSEG2=3 y RJW=1:
16 MHz / 2 / 16 TQ = 500 kbit/s, punto de muestreo 75%.
La configuracion anterior con FIRC producia errores al transmitir.

Archivos: generate/src/Clock_Ip_Cfg.c, ClockYaml.txt y
Lab2_CAN_RX_Interrupt2.mex reflejan FXOSC. La regeneracion completa de Config
Tools no se ha probado; comprobar fuente y timing si se regenera.

Compilar con GCC ARM 10.2 de S32DS: `make -C Debug_FLASH -j4 all`.
ELF: Debug_FLASH/CAN_MOTOR2.elf. La compilacion C final no tiene errores;
el linker conserva avisos del SDK sobre ABI de enums con sus bibliotecas.
Respaldos de la version anterior: src/main_autotest_5deg.c.bak y
src/motor_control_5deg.inc.bak.

Referencias del protocolo y del reloj:
- https://www.siggear.com/uploads/PCB-Driver-User-Manual.pdf
- https://www.steadywin.cn/en/col.jsp?id=124
- https://community.nxp.com/t5/S32K/NXP-S32K312-CAN0-FIRC-vs-FXOSC-Clock-Source-Causing-CAN-Errors/td-p/2404460
