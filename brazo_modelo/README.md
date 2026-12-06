# Modelo del brazo de 4 GDL (MATLAB, Simscape y CAD)

Diseño y modelado del brazo hechos por Héctor Manuel Salazar Franco. El firmware final del brazo está en [`../firmware/s32k312_cobot`](../firmware/s32k312_cobot).

## Relación entre el modelo y el firmware

- **MATLAB:** cinemática inversa en lazo cerrado (CLIK) por mínimos cuadrados amortiguados, con λ = 0.02, Kp = 3 s⁻¹ y velocidad de tarea limitada a 0.15 m/s, más dinámica inversa de Newton–Euler con masas e inercias del CAD.
- **Firmware S32K312 (versión final):** usa la misma tabla DH. Como la pinza siempre va paralela al piso, la muñeca queda determinada y la cinemática inversa se resuelve en forma cerrada (codo arriba o codo abajo, la solución sin choque más cercana a la postura actual).

Parámetros DH principales: d1 = 0.180 m, a2 = 0.418 m, a3 = 0.380 m, a4 = 0.280 m (de la muñeca al centro de la pinza; la cota CAD es 279.58 mm). Par máximo calculado en el hombro: 12.5 N·m sin carga y 13.9 N·m con una pieza de 0.3 kg, sin fricción ni inercia del rotor.

## Contenido

| Archivo o carpeta | Qué hay |
|---|---|
| `AMR_Brazo_4GDL_Hallazgos.md` | Ficha técnica consolidada del AMR y del brazo: chasis, ruedas, motores, DH completa, pinza, pares, CAN, masas e inercias |
| `modelo_dinamico_pinza/Cobot_4GDL_CLIK_Gemelo.m` | CLIK con muñeca paralela, límites físicos y gemelo digital (versión con pinza) |
| `modelo_dinamico_pinza/Cobot_4GDL_Control_Cinematico_datos_reales.m` | Control cinemático con datos reales del robot |
| `modelo_dinamico_pinza/datos_dinamicos_cobot.m`, `par_cobot.m` | Masas, inercias y cálculo de pares |
| `modelo_dinamico_pinza/trayectoria_dinamica_cobot.csv` | Trayectoria de recoger y dejar con sus pares |
| `modelo_dinamico_pinza/configurar_gemelo.m` | Configuración del gemelo digital |
| `modelo_dinamico_pinza/interfaz_cobot_3d.py`, `cobot_mallas.npz` | Interfaz de escritorio con el brazo en 3D a partir de las mallas del CAD; manda comandos `$comando*HH` a 460800 baudios o funciona en simulación (`--sim`) |
| `simscape/Final_assembly*.slx`, `Final_assembly_DataFile.m`, `*.STEP` | Ensamble exportado de SolidWorks a Simscape Multibody y sus piezas |
| `simscape/Cobot_4GDL_CLIK_Gemelo.m` | Versión anterior del CLIK, antes de agregar la pinza |
| `simscape/prueba_inicio_virtual.m` | Prueba en el brazo virtual la secuencia de inicio calculada con el CAD |

Para abrir el modelo de Simscape se necesita MATLAB con Simscape Multibody. Las capturas del CAD están en [`../docs/fotos`](../docs/fotos).
