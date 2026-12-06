# Diagrama eléctrico (transcripción del pizarrón)

Foto original: `diagrama_alimentacion_pizarron.png`.

## Potencia
- Batería LiPo 6S (+) → fusible de 40 A → antispark → bornera de distribución (6 VCC / 6 GND; en el pizarrón aparece como "Wago").
- De la bornera salen:
  - B+ de la RoboClaw 128 (0x80) y de la RoboClaw 129 (0x81).
  - Fusible de 5 A → convertidor de la NUC.
  - Fusible de 2 A → reductor de 24 a 5 V → encoders Omron.
  - Fusible de 1 A → divisor de voltaje (100 k/10 k) → ADC de la Tlaloc (PTA13, J4 pin 5).
  - Brazo de 4 GDL a 24 V (fusible de 1 A reportado por el equipo).
- GND común: divisor, reductor, convertidor de la NUC, B− de las RoboClaw y GND de la Tlaloc.
- La Tlaloc se alimenta por USB desde la NUC. La IMU se alimenta desde la Tlaloc.

## Paro de emergencia (dos contactos)
- **NA:** S3 de las RoboClaw ↔ contacto NA ↔ GND de las RoboClaw. Detiene los motores por hardware.
- **NC:** PTE23 de la Tlaloc (J5 pin 9) ↔ contacto NC ↔ GND de la Tlaloc. La Tlaloc lo lee con antirrebote de 20 ms.
- No se usa relé.
