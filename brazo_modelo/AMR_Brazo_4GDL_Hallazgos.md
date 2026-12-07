---
title: AMR + Brazo de 4 GDL — Hallazgos técnicos consolidados
aliases:
  - Especificaciones del AMR y cobot
  - Ficha técnica integrada AMR
created: 2026-11-24
updated: 2026-11-24
tags:
  - robotica
  - AMR
  - mecanum
  - SolidWorks
  - MATLAB
  - CPS
  - CAN
  - documentacion-tecnica
status: consolidado-con-datos-pendientes
---

# AMR + brazo robótico de 4 GDL | Hallazgos técnicos

> [!abstract] Propósito
> Recopilación de la información compartida del **AMR de cuatro ruedas mecanum**, su **brazo robótico de 4 GDL**, el **gripper**, los **accionamientos**, el **modelo dinámico de MATLAB** y la **alimentación/comunicación CAN**. Preparada para consultarse en **Obsidian** y reutilizarse en el artículo de sistemas ciberfísicos (CPS).
>
> **Alcance:** datos del diseño, documentos técnicos y cálculos del gemelo digital. No incluye un análisis estructural final del AMR ni afirma una capacidad de carga experimental.

## Índice

- [[#1. Resumen de especificaciones]]
- [[#2. Chasis del AMR]]
- [[#3. Ruedas mecanum y transmisión]]
- [[#4. Motores y controladores del AMR]]
- [[#5. Brazo robótico de 4 GDL]]
- [[#6. Gripper y TCP]]
- [[#7. Modelo dinámico y pares calculados]]
- [[#8. Alimentación, CAN y parada]]
- [[#9. Datos confirmados y datos no determinados]]
- [[#10. Fuentes y evidencia]]
- [[#Anexo A. Centros de masa e inercias por eslabón]]

> [!info] Cómo interpretar los valores
> **Confirmado por el equipo:** proporcionado/confirmado en la conversación. **CAD/Modelo:** resultado de SolidWorks o MATLAB. **Catálogo:** especificación del fabricante, que puede corresponder a condiciones nominales diferentes de las de operación. **Derivado:** resultado aritmético. **No confirmado:** faltan datos para identificar una variante o propiedad física.

## 1. Resumen de especificaciones

| Sistema | Dato consolidado | Origen/estado |
|---|---:|---|
| AMR, chasis sin ruedas | **560 × 330 × 150 mm** | Confirmado por el equipo |
| AMR, huella exterior con ruedas | **630 × 507 mm** | Confirmado por el equipo |
| Altura de plataforma principal desde el piso | **178 mm** | Confirmado por el equipo |
| Huella configurada en Nav2 | **0.63 × 0.51 m** | Configuración indicada; aproxima huella real |
| Masa AMR | **16.32641 kg** | Valor CAD que el equipo indicó tomar como final |
| Ruedas | **4 mecanum, Ø 206 mm** | Confirmado por el equipo |
| Accionamiento AMR | **4 × CHP-42GP-775-ABHL** | PDF de materiales |
| Reducción del motorreductor AMR | **49:1** | Confirmado por el equipo |
| Reducción por poleas | **32/25 = 1.28:1** | Derivado |
| Brazo | **4 GDL, 4 × GIM8108-48** | PDF y modelo |
| Masa del brazo con gripper | **6.387894 kg** | MATLAB, versión actualizada |
| AMR + brazo sin objeto tomado | **22.714304 kg** | Suma de los dos modelos |
| Distancia base del brazo a centro AMR | **170 mm** | Confirmado por el equipo |
| Distancia J4 → centro de agarre | **279.58 mm** | Cota CAD; en MATLAB se utiliza 280 mm |
| Alimentación reportada del brazo | **24 V** | Reportada por el equipo |
| Bus del brazo | **CAN; dos terminaciones de 120 Ω** | Confirmado por el equipo |

> [!note] Interpretación de la masa
> La masa del AMR se consigna como **16.32641 kg**, tal como pidió el equipo. La suma **22.714304 kg** representa AMR + brazo con gripper, **sin añadir una pieza agarrada**. Las masas del brazo provienen del modelo dinámico y de densidades CAD, no de un pesaje completo independiente del robot.

## 2. Chasis del AMR

*(La captura del ensamble del chasis no se incluye en el repositorio; el render del conjunto está en [`../docs/fotos/CAD_render_AMR_brazo.png`](../docs/fotos/CAD_render_AMR_brazo.png).)*

### Dimensiones y construcción

| Parámetro | Valor |
|---|---|
| Largo × ancho × alto, chasis sin ruedas | 560 × 330 × 150 mm |
| Largo × ancho exterior, con ruedas | 630 × 507 mm |
| Altura de la plataforma principal respecto al piso | 178 mm |
| Diámetro de rueda | 206 mm; las ruedas sobresalen por encima de la plataforma |
| Segundo nivel | Base de 330 × 200 mm, con 90 mm de altura adicional reportada |
| Perfilería | Perfil de aluminio tipo **Bosch 20 × 20 mm** |
| Soleras | Aluminio **6061**, espesor **1/8 in = 3.175 mm** |
| Chumaceras | **8 unidades** para alinear los ejes |
| Ejes de rueda | Aluminio, diámetro **12 mm**, descritos como ejes fijos |
| Posición del brazo | Centro de la base a **170 mm** del centro del AMR |

### Despiece de soleras

| Solera | Cantidad | Unidad de dimensiones |
|---|---:|---|
| 5 × 6 | 2 | Pulgadas |
| 10 × 6 | 4 | Pulgadas |
| 3 × 6 | 8 | Pulgadas |

La huella exterior medida (630 × 507 mm) es próxima a la configuración de Nav2 (630 × 510 mm); diferencia de ancho **3 mm**. Esta coincidencia geométrica **no verifica** por sí sola otros parámetros de navegación, seguridad ni inflación de obstáculos.

> [!note] Altura del vehículo
> Los **178 mm** se refieren del piso a la plataforma principal. No son el diámetro de rueda ni la altura máxima exterior con ruedas, que miden 206 mm de diámetro. No se ha proporcionado una cota de **altura total con el brazo levantado**.

## 3. Ruedas mecanum y transmisión

![Rueda mecanum en SolidWorks](../docs/fotos/CAD_rueda_mecanum_medicion.png)

### Geometría, materiales y fabricación

| Parámetro | Especificación |
|---|---|
| Cantidad | **4 ruedas** |
| Diámetro exterior efectivo indicado | **206 mm** |
| Rodillos por rueda | **12** |
| Rodillos totales | **48** |
| Orientación de los rodillos | **45°** |
| Material de rodillos | **TPU** |
| Rodillos: relleno | **15 %** |
| Rodillos: paredes | **3** |
| Rodillos: flujo volumétrico | **3 mm³/s** |
| Cuerpo de rueda | **PETG** |
| Cuerpo: relleno | **15 %** |
| Cuerpo: paredes | **4** |
| Rodamientos por rodillo | **2** |
| Rodamientos por rueda | **24** |
| Rodamientos de las 4 ruedas | **96** |
| Rodillos ensamblados | Con rodamientos y tornillos |
| Transmisión a rueda | Poleas impresas en **PETG** |

> [!warning] Sobre la captura de SolidWorks
> La medición visual que mostraba **25,462.88 mm²** de área y **810.56 mm de perímetro** corresponde a una **cara seleccionada**, no al diámetro exterior. El diámetro **206 mm** se confirmó por separado mediante la información aportada por el equipo.

### Poleas

| Elemento | Dientes |
|---|---:|
| Polea en motor | **25** |
| Polea en rueda | **32** |

$$
i_{\mathrm{poleas}}=\frac{Z_\mathrm{rueda}}{Z_\mathrm{motor}}=\frac{32}{25}=\boxed{1.28:1}
$$

Sin considerar pérdidas, la rueda gira al **78.125 %** de la velocidad del eje del motorreductor; el par se multiplica idealmente por **1.28** en la transmisión de poleas.

## 4. Motores y controladores del AMR

### Motorreductor de tracción

| Dato | Especificación |
|---|---|
| Fabricante/modelo | **Chihai Motor CHP-42GP-775-ABHL** |
| Cantidad | **4** |
| Tipo | Motor DC con reductor planetario y encoder incremental magnético |
| Diámetro exterior | **42 mm** |
| Eje | Tipo **D**, Ø **8 mm** |
| Longitud de eje | **22 mm** |
| Encoder | Magnético incremental; conector de 4 pines según el documento de materiales |
| Rango de alimentación documentado | **6–24 V DC** (familia de motor) |
| Relación instalada | **49:1**, confirmada por el equipo |
| Voltaje exacto de la variante/operación | **No confirmado**; el equipo cree que es 24 V |

### Controladores de tracción

| Dato | Especificación |
|---|---|
| Controlador | **RoboClaw ST 2x45A** |
| Cantidad | **2** |
| Función | Dos motores DC por controlador; control de velocidad, dirección y posición; soporte de encoders |

### Reducción total de tracción

$$
i_\mathrm{total}=i_\mathrm{planetario}\,i_\mathrm{poleas}=49\left(\frac{32}{25}\right)=\boxed{62.72:1}
$$

### Valores de variante compartidos durante la investigación previa

| Variante de catálogo, motor 49:1 | 12 V | 24 V |
|---|---:|---:|
| Par nominal de salida del motorreductor | 3 N·m | 4 N·m |
| Velocidad nominal de salida | 60 rpm | 130 rpm |
| Par ideal de rueda tras poleas | 3.84 N·m | 5.12 N·m |
| Velocidad nominal ideal de rueda | 46.875 rpm | 101.5625 rpm |

> [!warning] Sin asignar variante
> Estos son **datos de variantes compartidos en la investigación anterior**, no una identificación definitiva de los cuatro motores instalados. No se debe publicar una velocidad o un par nominal único del AMR hasta confirmar la versión exacta 12/24 V. El suministro de 24 V de la batería no necesariamente identifica la placa de características del motor.

## 5. Brazo robótico de 4 GDL

![Ensamble del AMR con brazo montado](../docs/fotos/CAD_render_AMR_brazo.png)

![Cotas del brazo](../docs/fotos/CAD_brazo_cotas.png)

### Construcción y dimensiones

| Parámetro | Especificación |
|---|---|
| Grados de libertad | **4** |
| Motores articulares | **4 × SteadyWin GIM8108-48** |
| Material de piezas estructurales impresas | **PETG** |
| Eslabones tubulares | **Aluminio crudo** |
| Diámetro exterior de tubo | **1.5 in = 38.1 mm** |
| Espesor de pared aproximado | **2 mm** (no confirmado) |
| Base del brazo respecto al centro del AMR | **170 mm** |
| Masa de base fija del modelo | **2.040243 kg** |
| Masa de partes móviles del modelo con gripper | **4.347651 kg** |
| Masa del brazo con gripper | **6.387894 kg** |

La imagen de cotas del brazo muestra, entre otras, distancias **179.95 mm**, **400 mm** y **380 mm**. Para cinemática/dinámica se usan los **parámetros DH** de la tabla siguiente, que no deben confundirse automáticamente con cada cota física del ensamble.

### Parámetros DH del modelo actualizado (`datos_dinamicos_cobot.m`)

| Eje | a (m) | α (rad) | d (m) | Offset angular (°) | Signo DH |
|---|---:|---:|---:|---:|---:|
| J1 | 0 | −π/2 | 0.17995 | 0 | +1 |
| J2 | 0.41761 | 0 | −0.07550 | 13.091 | +1 |
| J3 | 0.38000 | 0 | 0 | −165.361 | −1 |
| J4 | 0.28000 | 0 | 0 | 180 | +1 |

Convención angular: `theta_i = signo_dh(i) * q_i + theta_off(i)`. El valor `a4 = 0.280 m` del modelo actualizado representa la distancia desde J4 al TCP, aproximada a partir de la medida CAD **279.58 mm**.

### Motor SteadyWin GIM8108-48 (ficha técnica del PDF)

| Dato | Valor |
|---|---|
| Cantidad | **4** |
| Driver reportado | **GDZ468** |
| Tipo | BLDC + reductor planetario de 2 etapas + control integrado |
| Relación de reducción | **48:1** |
| Tensión nominal de ficha | **36 V** |
| Rango de tensión de ficha | **12–36 V** |
| Tensión reportada de operación | **24 V** |
| Potencia nominal de ficha | **191 W** |
| Par nominal de ficha | **45.0 N·m** |
| Par pico/de bloqueo de ficha | **131.6 N·m** |
| Velocidad nominal después de reducción | **32 rpm** |
| Velocidad máxima después de reducción | **40 rpm** |
| Corriente nominal de ficha | **5.3 A** |
| Corriente pico de ficha | **20.9 A** |
| Juego de reductor | **15 arcmin** |
| Masa sin driver de ficha | **762.4 g** |
| Masa con driver de ficha | **780.4 g** |
| Masa del motor utilizada por el modelo MATLAB | **762.7 g** |
| Comunicación | **CAN / Type-C** (especificación de ficha) |

> [!warning] Especificación ≠ par real
> Los **45 N·m nominales** y **131.6 N·m pico/de bloqueo** se citan de la **ficha de catálogo** del GIM8108-48. **No** son una lectura de torque de cada articulación a 24 V. El gemelo digital calcula el par **requerido por la trayectoria**, que se documenta por separado.

## 6. Gripper y TCP

![Cota CAD del gripper](../docs/fotos/CAD_gripper_TCP_279mm.png)

| Parámetro | Valor |
|---|---|
| Tipo | Pinza mecánica con estructura impresa en 3D |
| Material estructural | **PETG** |
| Modelo de servo | **JX CLS-12V7346** |
| Masa de la estructura impresa | **79.27 g** (medida de CAD informada) |
| Masa nominal de catálogo del servo consultada inicialmente | **73 g** |
| Masa del servo utilizada en la versión actualizada del modelo | **70 g** (indicada como pesada en el archivo MATLAB) |
| Masa del gripper + servo, modelo actualizado | **149.268 g** |
| Distancia J4 → TCP medida en CAD | **279.58 mm** |
| Distancia J4 → TCP empleada en MATLAB | **280 mm** |
| Diámetro del objeto usado como referencia geométrica | **24.64 mm** |
| Vector del CG del gripper desde J4, modelo | **[0.161246, −0.007507, 0.000615] m** |

> [!info] Sobre la diferencia 70 / 73 g
> El **primer cálculo** usó 73 g de ficha y daba **152.27 g** para el gripper. El archivo `Actualizacion_gripper.zip` describe un **servo de 70 g pesado** y usa **149.268 g** para el gripper completo. **La versión actualizada del ZIP tiene prioridad para los cálculos dinámicos**. No volver a sumar el servo: su masa ya está dentro del eslabón L4 del archivo actualizado.

El TCP es el **centro de agarre** cuando la pinza está abierta para un objeto de **24.64 mm** de diámetro. La cota de **279.58 mm** parte del eje rotativo del último motor **GIM8108-48 (J4)**. El TCP no es equivalente al centro de masa del gripper.

## 7. Modelo dinámico y pares calculados

### Archivos del modelo actualizado

La fuente de referencia es **`Actualizacion_gripper.zip`** (su contenido está en [`modelo_dinamico_pinza/`](modelo_dinamico_pinza/)), que incluye:

- `datos_dinamicos_cobot.m`: parámetros DH, masas, centros de gravedad y tensores de inercia.
- `par_cobot.m`: dinámica inversa tipo Newton–Euler; devuelve pares de salida en N·m.
- `trayectoria_dinamica_cobot.csv`: muestras de trayectoria, posiciones, velocidades, aceleraciones, pares y pasos.
- `configurar_gemelo.m`: configuración del gemelo para Simscape y corrección de masas.
- `Cobot_4GDL_CLIK_Gemelo.m`, `Cobot_4GDL_Control_Cinematico_datos_reales.m`, `interfaz_cobot_3d.py` y `cobot_mallas.npz`.

### Trayectoria documentada en el CSV

| Parámetro | Resultado |
|---|---:|
| Muestras | **4,297** |
| Intervalo entre muestras | **0.02 s** |
| Frecuencia | **50 Hz** |
| Tiempo registrado | **0.02 a 85.94 s** |
| Escenario A | Sin pieza adicional |
| Escenario B | Pieza hipotética de **0.3 kg** en el TCP |

El CSV contiene etapas de reposo, pose lista, apertura/cierre de la pinza, aproximación a la pieza, levantamiento, entrega y retorno.

### Par absoluto máximo requerido en esta trayectoria

| Articulación | Sin pieza (N·m) | Con pieza de 0.3 kg (N·m) | Instante del pico con 0.3 kg | Etapa |
|---|---:|---:|---:|---|
| J1 | **0.0946** | **0.1224** | 35.08 s | Sobre la pieza |
| J2 | **12.4966** | **13.8941** | 20.64 s | Ir a pose lista |
| J3 | **4.9860** | **6.0213** | 22.02 s | Ir a pose lista |
| J4 | **0.2876** | **1.1269** | 50.22 s | Subir |

**Articulación con el mayor par calculado:** **J2**, con **13.8941 N·m** en el escenario de 0.3 kg. Todos los máximos calculados de esta trayectoria son menores que los **45 N·m nominales de catálogo**, sin que eso constituya una validación de operación a 24 V.

> [!warning] Alcance del cálculo dinámico
> `par_cobot.m` calcula una estimación de dinámica inversa de las juntas y **no incluye fricción ni inercia del rotor de los motores**, como aclara su cabecera. Los valores de par del CSV **no son mediciones directas** de los controladores físicos.

### Estimación extrapolada de límite por torque (no capacidad real)

El análisis previo calculó, usando la relación entre los escenarios de 0 y 0.3 kg **sobre esta misma trayectoria** y restringiendo el valor absoluto estimado de torque por articulación:

| Criterio matemático de torque | Masa adicional de pieza estimada | Articulación limitante |
|---|---:|---|
| No superar 45 N·m nominales (catálogo) | **≈ 5.34 kg** | J2 |
| No superar 22.5 N·m (criterio conservador de 2:1 sobre el valor nominal) | **≈ 1.80 kg** | J2 |

> [!danger] No presentar como carga útil máxima del robot
> Estas cifras son **extrapolaciones del modelo** con geometría y trayectoria constantes. **No contemplan** resistencia de piezas impresas, deformación estructural, fuerza de agarre, fricción, inercia interna del motor, límite de corriente real ni disponibilidad de 45 N·m a la alimentación de 24 V. No prueban qué masa puede levantar el brazo.

### Estado del movimiento real reportado

El equipo indicó haber ejecutado **4 secuencias de movimiento**, todas llegando al mismo destino. No se dispone en esta recopilación de medidas numéricas de error o archivos ROS bag de esas cuatro ejecuciones. Este dato se registra como observación reportada, **independiente de las muestras de la simulación**.

## 8. Alimentación, CAN y parada

### Datos reportados del sistema

| Parámetro | Dato recopilado |
|---|---|
| Controlador principal del brazo | **NXP S32K312MINI-EVB** |
| Motores articulares | **4 × GIM8108-48** |
| Tensión de alimentación del brazo | **24 V**, confirmada por el equipo |
| Alimentación | Desde batería común, mediante cableado reportado por el equipo |
| Fusible reportado en el circuito del brazo | **1 A**, ubicación exacta y adecuación no verificadas |
| Corriente total observada en movimiento | **0.7 A**, según medición reportada del equipo |
| Comunicación con motores | **Un bus CAN compartido** |
| Terminación en extremo NXP | **120 Ω** |
| Terminación en último motor | **120 Ω**, añadida físicamente |
| Procedimiento de parada reportado | NXP envía un **comando CAN** a los motores para detenerlos |
| Voltaje específico de motores AMR | **No confirmado**; se cree que es la misma batería de 24 V |

### Resistencia de terminación equivalente

Con el bus desconectado de la alimentación y dos resistencias de 120 Ω entre CAN-H y CAN-L, una a cada extremo:

$$
R_\mathrm{eq}=\left(\frac{1}{120\ \Omega}+\frac{1}{120\ \Omega}\right)^{-1}=\boxed{60\ \Omega}
$$

La lectura cercana a 60 Ω es **esperable** entre CAN-H y CAN-L si no existen terminadores adicionales ni condiciones de medición que alteren el valor. El equipo informó que la resistencia de 120 Ω final fue añadida al último motor y que la NXP ya dispone de otra de 120 Ω.

### Corriente y potencia reportadas

Bajo el **supuesto de que 0.7 A sea la corriente total de entrada desde la fuente a 24 V**, la potencia eléctrica instantánea correspondiente sería:

$$
P=VI=(24\ \mathrm V)(0.7\ \mathrm A)=\boxed{16.8\ \mathrm W}
$$

No se infiere el **par pico de cada articulación** a partir de una corriente total de alimentación compartida. Tampoco se debe confundir el dato **1 A** del fusible informado con un dimensionamiento eléctrico validado; un consumo transitorio puede ser superior al observado.

> [!warning] Parada por CAN
> En la implementación descrita, la NXP solicita la detención mediante comunicación CAN. **No equivale por sí sola a un paro de emergencia de seguridad independiente o certificado**, ni demuestra que se corte la potencia del AMR y del brazo.

## 9. Datos confirmados y datos no determinados

### Resueltos con la información disponible

- [x] Dimensiones principales del AMR y comparación con huella de Nav2.
- [x] Materiales, soleras y cantidad de chumaceras.
- [x] Masa de referencia del AMR y suma de AMR + brazo.
- [x] Materiales, construcción, diámetro, rodillos y rodamientos de ruedas mecanum.
- [x] Relación de poleas y reducción global mecánica.
- [x] Modelos y cantidades de motores y controladores.
- [x] Geometría y masa del brazo en el modelo actualizado.
- [x] Geometría, modelo de servo y masas del gripper.
- [x] Modelo DH y pares estimados para trayectoria definida.
- [x] Cableado CAN básico y dos terminaciones de 120 Ω reportadas.

### Conservar como “no confirmado”, sin inventar

- [ ] **Variante exacta (12/24 V) del motor CHP-42GP-775-ABHL:** el equipo considera probable 24 V, pero no identificó la variante de placa.
- [ ] **Espesor real de la pared de los tubos:** 2 mm es un aproximado.
- [ ] **Altura total exterior del conjunto con brazo levantado:** no se proporcionó cota.
- [ ] **Capacidad de carga real de la pinza/brazo:** no establecida por los cálculos dinámicos.
- [ ] **Par articular real medido individualmente:** el dato de 0.7 A es corriente conjunta, no torque por eje.
- [ ] **Características detalladas de fijaciones y altura de capa de impresión:** no se proporcionaron.
- [ ] **Fotografías reales del AMR con el brazo montado:** aún no incluidas en los archivos de esta nota; sí se dispone de CAD del conjunto.

## 10. Fuentes y evidencia

### Archivos originales incluidos en esta carpeta Obsidian

1. **Evidencia Fotográfica Materiales (PDF interno del equipo, no incluido)**: lista de RoboClaw, motorreductor Chihai, balero SHF14, NXP y GIM8108-48. La tabla del GIM8108-48 está en la **página 6**.
2. **`Actualizacion_gripper.zip`** (su contenido está en [`modelo_dinamico_pinza/`](modelo_dinamico_pinza/)): modelo dinámico más reciente, trayectoria y scripts del brazo con gripper.
3. Capturas CAD (en `../docs/fotos/`):
   - [AMR con brazo](../docs/fotos/CAD_render_AMR_brazo.png)
   - [Medición de la rueda mecanum](../docs/fotos/CAD_rueda_mecanum_medicion.png)
   - [Cotas del brazo](../docs/fotos/CAD_brazo_cotas.png)
   - [Gripper y cota TCP](../docs/fotos/CAD_gripper_TCP_279mm.png)

### Referencias de fabricante que figuraban en la documentación aportada

- Chihai, familia de motorreductores: <https://www.airsoftmotor.com/encoder-motor/planetary-reducer-with-encoder/planetary-gear-encoder-motor.html>
- RoboClaw ST 2x45A: <https://www.gobilda.com/roboclaw-st-2x45a-motor-controller/>
- NXP S32K312MINI-EVB: <https://www.nxp.com/part/S32K312MINI-EVB>
- SteadyWin GIM8108-48: <https://steadywin-motor.com/products/joint-module-high-torque-planetary-reduction-motor-precision-control-servo-drive>

> [!note] Contexto del artículo IEEE
> Las fotografías iniciales del artículo CPS describían la coordinación de AMR, supervisión, estación CNC y visión, pero **no aportaban** los detalles mecánicos y eléctricos aquí recopilados. Este documento cubre esas especificaciones a partir de los datos del equipo y sus archivos, no de una tabla experimental que ya estuviera publicada en el artículo.

## Anexo A. Centros de masa e inercias por eslabón

Datos de la versión actualizada de `datos_dinamicos_cobot.m`. Cada **centro de masa `c`** está expresado en el sistema DH del eslabón respectivo y cada **`c0`** en el marco base con el brazo en reposo. Las inercias están referidas al **centro de masa** en los ejes DH del eslabón, en kg·m².

| Eslabón | Masa (kg) | `c` local (m) | `c0` desde base en reposo (m) |
|---|---:|---|---|
| Base fija | 2.040243 | — | [−0.000448, −0.000242, −0.040070] |
| L1 | 1.261353 | [−0.005211, 0.026883, −0.001154] | [−0.005211, −0.001154, 0.153067] |
| L2 | 1.521438 | [−0.058517, 0.025246, 0.001401] | [0.344043, −0.074099, 0.074026] |
| L3 | 1.249316 | [−0.062273, −0.000167, 0.073830] | [0.125443, −0.001670, 0.233055] |
| L4 | 0.315544 | [−0.188765, −0.003552, 0.002314] | [0.152809, −0.073186, 0.222871] |

**Tensor de inercia L1**:

$$
I_1=\begin{bmatrix}4.215104\cdot10^{-3}&2.192884\cdot10^{-4}&7.606507\cdot10^{-6}\2.192884\cdot10^{-4}&1.440248\cdot10^{-3}&-3.302175\cdot10^{-5}\7.606507\cdot10^{-6}&-3.302175\cdot10^{-5}&4.663061\cdot10^{-3}\end{bmatrix}
$$

**Tensor de inercia L2**:

$$
I_2=\begin{bmatrix}3.871169\cdot10^{-3}&-5.938022\cdot10^{-6}&1.430694\cdot10^{-4}\-5.938022\cdot10^{-6}&2.661959\cdot10^{-2}&4.551793\cdot10^{-5}\1.430694\cdot10^{-4}&4.551793\cdot10^{-5}&2.935051\cdot10^{-2}\end{bmatrix}
$$

**Tensor de inercia L3**:

$$
I_3=\begin{bmatrix}9.972645\cdot10^{-4}&1.314823\cdot10^{-5}&-1.132167\cdot10^{-4}\1.314823\cdot10^{-5}&2.000133\cdot10^{-2}&4.850513\cdot10^{-6}\-1.132167\cdot10^{-4}&4.850513\cdot10^{-6}&2.014357\cdot10^{-2}\end{bmatrix}
$$

**Tensor de inercia L4**:

$$
I_4=\begin{bmatrix}1.816284\cdot10^{-4}&6.375191\cdot10^{-5}&5.274544\cdot10^{-5}\6.375191\cdot10^{-5}&1.944059\cdot10^{-3}&-1.715856\cdot10^{-6}\5.274544\cdot10^{-5}&-1.715856\cdot10^{-6}&1.952042\cdot10^{-3}\end{bmatrix}
$$

> [!note] Calidad del modelo
> El archivo MATLAB declara haber comprobado el centro de masa DH frente al CAD en **20 posturas** con error inferior a **0.01 mm**; este es un resultado reportado por el código fuente. También advierte que las masas de las piezas PETG derivan de densidades asignadas en SolidWorks, y pueden diferir de piezas impresas con relleno parcial.

---

**Documento consolidado** · AMR + brazo 4 GDL · Base: datos confirmados por el equipo, CAD, PDF técnico de materiales y ZIP dinámico actualizado del 24 de noviembre de 2026.
