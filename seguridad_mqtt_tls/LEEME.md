# TLS + usuarios + ACL para el broker MQTT de la celda

## Qué cambia

| Listener | Dónde | Seguridad | Quién lo usa |
|---|---|---|---|
| 1883 | `192.168.50.122` (cable `eno1`, dentro del AMR) | usuario/contraseña + ACL | Tlaloc y los puentes ROS 2 de la NUC |
| 8883 | todas las interfaces (WiFi) | **TLS 1.2** + usuario/contraseña + ACL | UR3, Kinova/riel, dashboard, pruebas |

- Ya no se aceptan conexiones anónimas.
- El usuario `celda` puede leer `tlaloc/status`, pero **no puede mandar velocidad al AMR**.
- Mosquitto ya arranca aunque la Tlaloc esté desconectada. Antes fallaba porque `192.168.50.122` no existía.

> **Importante:** cuando el broker empiece a pedir contraseña, el firmware viejo de la Tlaloc ya no se va a poder conectar. Haz los pasos 1 a 5 juntos, antes de volver a conectar la Tlaloc.

---

## 1. Copiar a la NUC (desde PowerShell, en la carpeta donde descargaste el archivo)
```powershell
scp tls_mosquitto.tar.gz ciberfisicos1@10.43.94.69:~
```

## 2. Instalar el broker (en la NUC)
```bash
cd ~ && tar -xzf tls_mosquitto.tar.gz && cd tls_mosquitto
sudo bash instalar_broker.sh
```
Al terminar debe decir `OK: Mosquitto activo` y mostrar los puertos 1883 y 8883. Si algo falla, el script restaura la configuración anterior por sí solo.

## 3. Credenciales de los puentes ROS 2 (en la NUC)
```bash
mkdir -p ~/.config/tlaloc
nano ~/.config/tlaloc/mqtt.env
```
Contenido del archivo (pon la contraseña que le diste al usuario `nuc`):
```
TLALOC_MQTT_USER=nuc
TLALOC_MQTT_PASS=la_contraseña_de_nuc
```
Guarda (Ctrl+O, Enter, Ctrl+X) y protege el archivo:
```bash
chmod 600 ~/.config/tlaloc/mqtt.env
```

## 4. Actualizar los puentes (en la NUC)
```bash
cd ~/tlaloc_ws/src/tlaloc_mqtt_bridge/tlaloc_mqtt_bridge
mkdir -p ~/respaldo_bridge && cp *.py ~/respaldo_bridge/
cp ~/tls_mosquitto/bridge_parchado/*.py .
cd ~/tlaloc_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select tlaloc_mqtt_bridge
```
El único cambio es que cada puente llama a `aplicar_credenciales(self.client)` justo después de crear el cliente MQTT. Si faltan las credenciales, el nodo no arranca. Así el robot se queda bloqueado en lugar de moverse sin supervisión.

## 5. Firmware de la Tlaloc (S32 Design Studio)
En `src/tlaloc_network_config.h`, antes del último `#endif`:
```c
#define TLALOC_MQTT_USER "tlaloc"
#define TLALOC_MQTT_PASS "la_contraseña_de_tlaloc"
```
En `src/main.c`, dentro de `s_mqtt_info`, cambia estas dos líneas:
```c
    .client_user = TLALOC_MQTT_USER,
    .client_pass = TLALOC_MQTT_PASS,
```
Haz Clean + Build y programa la placa. lwIP ya admite usuario y contraseña; no hay que modificar nada más.

---

## 6. Pruebas (sirven como evidencia para el artículo)
Define tus contraseñas en la terminal para no escribirlas en cada comando:
```bash
read -s -p "clave celda: " PC; echo
read -s -p "clave nuc: " PN; echo
CA=/etc/mosquitto/certs/ca.crt
```

**a) TLS funciona.** En una terminal:
```bash
mosquitto_sub -h 127.0.0.1 -p 8883 --cafile $CA -u celda -P "$PC" -t 'celda/#' -v
```
En otra terminal (vuelve a definir `PC` y `CA`):
```bash
mosquitto_pub -h 127.0.0.1 -p 8883 --cafile $CA -u celda -P "$PC" -t celda/prueba -m hola
```
→ En la primera terminal debe aparecer `celda/prueba hola`.

**b) Sin contraseña, la conexión se rechaza:**
```bash
mosquitto_pub -h 127.0.0.1 -p 8883 --cafile $CA -t celda/prueba -m x
```
→ `Connection error: Connection Refused: not authorised.`

**c) Sin TLS no se puede entrar al 8883:**
```bash
mosquitto_pub -h 127.0.0.1 -p 8883 -u celda -P "$PC" -t celda/prueba -m x
```
→ Debe fallar.

**d) `celda` no puede mover el AMR.** Con la Tlaloc conectada, escucha como `nuc`:
```bash
mosquitto_sub -h 192.168.50.122 -u nuc -P "$PN" -t 'tlaloc/cmd_vel' -v
```
y publica como `celda`:
```bash
mosquitto_pub -h 127.0.0.1 -p 8883 --cafile $CA -u celda -P "$PC" -t tlaloc/cmd_vel -m '{"vx":0.1}'
```
→ El mensaje **no debe aparecer**: la ACL lo descarta.

**e) La Tlaloc se conecta con su usuario.** En el log del UART debe aparecer `MQTT CONNECTED`, y en la NUC:
```bash
mosquitto_sub -h 192.168.50.122 -u nuc -P "$PN" -t 'tlaloc/status' -v
```

Toma captura de pantalla de a) a e).

## Volver a la configuración anterior
```bash
ls -d /etc/mosquitto/respaldo_*        # elige el más reciente
sudo cp -a /etc/mosquitto/respaldo_XXXX/conf.d/. /etc/mosquitto/conf.d/
sudo systemctl restart mosquitto
cp ~/respaldo_bridge/*.py ~/tlaloc_ws/src/tlaloc_mqtt_bridge/tlaloc_mqtt_bridge/
```
