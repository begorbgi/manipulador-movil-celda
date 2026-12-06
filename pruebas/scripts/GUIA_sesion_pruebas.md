# Guía para la sesión con la protoboard

Orden pensado para que cada paso confirme lo que necesita el siguiente.
Tiempo total aproximado: **2 h a 2 h 30 min**.

---

## 0. Firmware de pruebas (S32 Design Studio)
- `main.c` línea ~1109: `>=5000U` → `>=30000U` (diagnóstico por UART cada 30 s).
- `OMRON_MQTT_MS 20U` y el cambio en `OmronMqttPoll` (ya hecho).
- Clean + Build y programar.

## 1. Revisión eléctrica (10 min)
Con la batería conectada, en el UART de la Tlaloc deben aparecer:
- `IMU WHO_AM_I=0x71` (o 0x70)
- `RC BATERIA 0x80=~24V 0x81=~24V`
- `BATT: ok=1`
- Paro liberado → `ESTOP ... normal`

Si alguno falla, no sigas: mándame el log.

## 2. Signo de la IMU (5 min)
```bash
source /opt/ros/jazzy/setup.bash && source ~/tlaloc_ws/install/setup.bash
ros2 launch tlaloc_bringup sensors.launch.py
# en otra terminal:
ros2 topic echo /imu/data_raw --field angular_velocity.z
```
Gira el robot **a mano hacia la izquierda** (antihorario visto desde arriba): `z` debe ser **positivo**.

## 3. Comunicación v2 (10 min, sin tocar nada)
```bash
mkdir -p ~/pruebas_red/v2 && cd ~/pruebas_red/v2
read -s -p "clave nuc: " PN; echo
timeout 600 mosquitto_sub -h 192.168.50.122 -u nuc -P "$PN" -t 'tlaloc/#' -F '%U %t %p' > telemetria_10min.txt &
ping -c 3000 -i 0.2 192.168.50.200 > ping_10min.txt
```
Mientras corre, puedes hacer el paso 4 en otra terminal.

## 4. EKF: deriva en reposo (10 min, robot quieto en el piso)
```bash
source /opt/ros/jazzy/setup.bash && source ~/tlaloc_ws/install/setup.bash
ros2 launch tlaloc_bringup localization.launch.py
# en otra terminal, espera ~20 s a que la localización sea válida y luego:
mkdir -p ~/pruebas_ekf && cd ~/pruebas_ekf
timeout 600 ros2 bag record -o ekf_reposo_v2 /odom /tlaloc/wheel/odom_raw /imu/data_raw /tlaloc/localization_valid /tlaloc/status
```
**No toques el robot ni la mesa durante los 10 min.**

## 5. EKF: reinicio de la Tlaloc (3 min)
Con `localization.launch.py` todavía corriendo:
```bash
cd ~/pruebas_ekf
ros2 bag record -o ekf_reinicio_v2 /odom /tlaloc/wheel/odom_raw /imu/data_raw /tlaloc/localization_valid /tlaloc/status /tlaloc/encoder_session
```
1. Espera 30 s.
2. Presiona el **botón RESET** de la Tlaloc y **anota la hora** (o di "ahora" en voz alta si alguien graba video).
3. Espera a que vuelva: en el UART debe aparecer `MQTT CONNECTED` (unos 20–25 s, por el retardo de 15 s del firmware).
4. Espera 60 s más y detén la grabación con Ctrl+C.

Lo que se va a medir: cuánto tarda en declararse inválida la localización, cuánto tarda en recuperarse, y si `/odom` salta al recuperar.

## 6. Pruebas en banco (robot LEVANTADO, ~20 min)
Detén todo lo de ROS (Ctrl+C) y corre:
```bash
cd ~/pruebas_manana
python3 pruebas_banco.py latencia -n 20
python3 pruebas_banco.py seguimiento --vx 0.05 0.10 0.15 0.20
python3 pruebas_banco.py paro --vx 0.10 -n 10
python3 pruebas_banco.py watchdog --vx 0.10 -n 10
python3 pruebas_banco.py estop -n 5
```

## 7. Pruebas en el piso (~40 min)
Marca en el piso un punto de inicio y una línea de 1 m con cinta de color. Para el giro, pega una tira de cinta en el chasis que apunte a una marca del piso.
```bash
source /opt/ros/jazzy/setup.bash && source ~/tlaloc_ws/install/setup.bash
ros2 launch tlaloc_bringup motion.launch.py
# en otra terminal:
cd ~/pruebas_manana
python3 pruebas_piso.py recto -n 5 --v 0.10 --d 1.0
python3 pruebas_piso.py lateral -n 5 --v 0.10 --d 1.0
python3 pruebas_piso.py giro -n 5 --w 0.30 --vueltas 1
```
Después de cada ensayo, mide con cinta cuánto avanzó realmente y cuánto se desvió. En el giro, mide cuántos grados giró de más o de menos respecto a 360.
**Ten la mano sobre el paro de emergencia en todo momento.**

## 8. Empaquetar y mandar
```bash
cd ~ && tar -czf resultados_manana.tar.gz pruebas_red/v2 pruebas_ekf pruebas_banco pruebas_piso
```
```powershell
scp ciberfisicos1@10.43.94.69:~/resultados_manana.tar.gz .
```

---
Si el tiempo no alcanza, este es el orden de prioridad: **6 → 7 (recto y giro) → 5 → 4 → 3**.
