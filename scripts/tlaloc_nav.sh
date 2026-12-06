#!/usr/bin/env bash
# tlaloc_nav.sh - Arranca la navegacion del AMR Tlaloc con un solo comando (en la NUC).
#
# Uso:
#   ~/tlaloc_nav.sh                 arranca navegacion + brazo; homing del brazo; si queda en
#                                   pose de trabajo, arma el robot
#   ~/tlaloc_nav.sh optix           igual, pero tambien con optix_bridge (rutina real)
#   ~/tlaloc_nav.sh sinbrazo        sin el brazo (arma en cuanto Nav2 este listo)
#   ~/tlaloc_nav.sh sincamara       sin la camara (por defecto arranca camara + triangulacion)
#   ~/tlaloc_nav.sh limpiar         cierra TODO lo de ROS que haya quedado abierto y limpia la
#                                   memoria compartida (si AMCL se traba o rechaza metas)
#   ~/tlaloc_nav.sh armar           solo re-arma (despues de un FAULT), en otra terminal
#   ~/tlaloc_nav.sh desarmar        bloquea el movimiento (salida a cero)
#   ~/tlaloc_nav.sh soltar          suelta los motores del brazo (SUJETARLO ANTES), otra terminal
#   ~/tlaloc_nav.sh trabajo         lleva el brazo a la pose de trabajo, en otra terminal
#   ~/tlaloc_nav.sh mapa=/ruta.yaml usa otro mapa (por defecto ~/mapas/celda_v1.yaml)
#
# Mientras corre muestra solo los avisos importantes. Todo lo demas queda en ~/logs/.
# Ctrl+C cierra todo (navegacion y brazo).

set -u
set -m   # cada proceso en su propio grupo: Ctrl+C lo maneja este script

WS="$HOME/tlaloc_ws"
MAPA="$HOME/mapas/celda_v1.yaml"
OPTIX="false"
ACCION="navegar"
ESPERA_NAV_S=180     # tiempo maximo para que Nav2 quede activo
ESPERA_ARME_S=40     # tiempo maximo para que la localizacion sea valida y se arme
BRAZO="true"
CAMARA="true"
ESPERA_RELOJ_S=90    # espera a que el reloj de la NUC se sincronice (NTP) antes de Nav2
PUERTO_BRAZO="/dev/serial/by-id/usb-P_E_Microcomputer_Systems_P_E_USB_MULTILINK_PEM73F607-if00"
ESPERA_HOMING_S=420  # tiempo maximo para pinza + homing + pose de trabajo

for arg in "$@"; do
    case "$arg" in
        armar)     ACCION="armar" ;;
        desarmar)  ACCION="desarmar" ;;
        optix)     OPTIX="true" ;;
        sinbrazo)  BRAZO="false" ;;
        sincamara) CAMARA="false" ;;
        limpiar)   ACCION="limpiar" ;;
        soltar)    ACCION="soltar" ;;
        trabajo)   ACCION="trabajo" ;;
        mapa=*)    MAPA="${arg#mapa=}" ;;
        -h|--help|ayuda) sed -n '2,19p' "$0"; exit 0 ;;
        *) echo "Argumento desconocido: $arg  (usa: armar | desarmar | optix | sinbrazo | sincamara | limpiar | soltar | trabajo | mapa=RUTA)"; exit 1 ;;
    esac
done

# --- Entorno ROS 2 -----------------------------------------------------------
# shellcheck disable=SC1091
set +u   # los setup.bash de ROS usan variables sin definir
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
[ -f "$HOME/hw03_ws/install/setup.bash" ] && source "$HOME/hw03_ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID=37
if [ -n "${SSH_CLIENT:-}" ]; then
    export ROS_STATIC_PEERS="${SSH_CLIENT%% *}"   # la laptop conectada por SSH (para RViz)
fi
export RCUTILS_COLORIZED_OUTPUT=0       # sin colores: el log queda legible con grep
export RCUTILS_LOGGING_BUFFERED_STREAM=0
export PYTHONUNBUFFERED=1

armar() {
    # El gate solo arma si el paro esta liberado y la localizacion es valida.
    # Despues exige un comando CERO antes de aceptar movimiento.
    local fin=$((SECONDS + ESPERA_ARME_S)) r
    while [ $SECONDS -lt $fin ]; do
        r=$(timeout 10 ros2 service call /tlaloc/arm_motion std_srvs/srv/Trigger 2>&1)
        if echo "$r" | grep -q "success=True"; then
            timeout 10 ros2 topic pub -w 1 -t 5 -r 10 /cmd_vel_nav geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
            echo "[OK] ARMADO: el robot ya acepta metas (2D Goal Pose en RViz)."
            return 0
        fi
        echo "     Esperando para armar: $(echo "$r" | grep -o "message='[^']*'" | head -1)"
        sleep 2
    done
    echo "[X] No se pudo armar en ${ESPERA_ARME_S} s. Revisa el paro de emergencia y que la Tlaloc este prendida."
    return 1
}

# 30-nov: Fast DDS deja memoria compartida "trabada" si un nodo muere con kill -9: despues AMCL
# no publica la pose y Nav2 rechaza metas ("Initial robot pose is not available").
PATRON_ROS="ros2 launch|ros2 run|/opt/ros/jazzy/lib/|tlaloc_ws/install|hw03_ws/install|_ros2_daemon"
# Solo lo del AMR (no toca una camara que se haya abierto en otra terminal)
PATRON_TLALOC="ros2 launch tlaloc|ros2 run tlaloc|tlaloc_ws/install|/opt/ros/jazzy/lib/nav2_|/opt/ros/jazzy/lib/robot_state_publisher|/opt/ros/jazzy/lib/rplidar_ros|/opt/ros/jazzy/lib/robot_localization"
PATRON_CAM="ros2 launch hw03_camera|ros2 launch hw_triangulation|hw03_ws/install"
limpiar_shm_si_libre() {
    # Solo si ya no queda NADA de ROS (si no, se romperia la comunicacion de lo que sigue vivo)
    if ! pgrep -f "/opt/ros/jazzy/lib/|tlaloc_ws/install|hw03_ws/install|ros2 launch|ros2 run" >/dev/null; then
        ros2 daemon stop >/dev/null 2>&1
        rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* /dev/shm/fast_datasharing_* 2>/dev/null
    fi
}
limpiar_ros() {
    if pgrep -f "$PATRON_ROS" >/dev/null; then
        pkill -INT -f "$PATRON_ROS" 2>/dev/null
        for _ in $(seq 1 20); do pgrep -f "$PATRON_ROS" >/dev/null || break; sleep 0.5; done
        pkill -9 -f "$PATRON_ROS" 2>/dev/null
        sleep 1
    fi
    ros2 daemon stop >/dev/null 2>&1
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* /dev/shm/fast_datasharing_* 2>/dev/null
}

brazo_en_trabajo() {
    timeout 10 ros2 topic echo /cobot/en_trabajo --once 2>/dev/null | grep -q "data: true"
}

case "$ACCION" in
    armar)    armar; exit $? ;;
    desarmar) timeout 10 ros2 service call /tlaloc/disarm_motion std_srvs/srv/Trigger | grep -o "message='[^']*'"; exit 0 ;;
    soltar)
        echo "Soltando los motores del brazo (debes estar sujetandolo)..."
        timeout 10 ros2 topic pub --once /cobot/cmd std_msgs/msg/String "{data: 'soltar'}" >/dev/null 2>&1 \
            && echo "[OK] Enviado 'soltar'." || echo "[X] No se pudo enviar (¿esta corriendo tlaloc_nav.sh con el brazo?)"
        exit 0 ;;
    trabajo)
        echo "Llevando el brazo a la pose de trabajo..."
        timeout 120 ros2 service call /cobot/trabajo std_srvs/srv/Trigger | grep -o "success=[A-Za-z]*\|message='[^']*'"
        exit 0 ;;
    limpiar)
        echo "Cerrando todo lo de ROS y limpiando la memoria compartida..."
        limpiar_ros
        echo "[OK] Limpio. Ya puedes correr  ~/tlaloc_nav.sh"
        exit 0 ;;
esac

# --- Navegar ---------------------------------------------------------------
if [ ! -f "$MAPA" ]; then
    echo "[X] No existe el mapa: $MAPA"; exit 1
fi
if pgrep -f "ros2 launch tlaloc_navegacion" >/dev/null || pgrep -f "ros2 launch tlaloc_bringup" >/dev/null; then
    echo "[!] Ya hay un launch corriendo. Ciérralo (Ctrl+C en su terminal) o corre:  ~/tlaloc_nav.sh limpiar"
    exit 1
fi
# Restos de una corrida anterior (nodos sueltos del AMR): se cierran antes de empezar.
if pgrep -f "$PATRON_TLALOC" >/dev/null; then
    echo "[!] Quedaron nodos del AMR de antes: se cierran."
    pkill -INT -f "$PATRON_TLALOC" 2>/dev/null
    for _ in $(seq 1 20); do pgrep -f "$PATRON_TLALOC" >/dev/null || break; sleep 0.5; done
    pkill -9 -f "$PATRON_TLALOC" 2>/dev/null; sleep 1
fi
limpiar_shm_si_libre

# 30-nov: si el reloj salta (NTP) mientras arranca Nav2, los TF quedan "del futuro" y no arranca.
if command -v timedatectl >/dev/null; then
    fin=$((SECONDS + ESPERA_RELOJ_S))
    until [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = "yes" ]; do
        if [ $SECONDS -ge $fin ]; then
            echo "[!] El reloj aun no esta sincronizado; sigo de todos modos."; break
        fi
        [ $((SECONDS % 10)) -eq 0 ] && echo "     Esperando a que el reloj se sincronice (NTP)..."
        sleep 1
    done
fi
if [ "$BRAZO" = "true" ] && pgrep -f "lib/tlaloc_navegacion/brazo_nxp" >/dev/null; then
    echo "[!] Ya hay un nodo del brazo corriendo. Ciérralo (Ctrl+C en su terminal) o corre:  pkill -f brazo_nxp"
    exit 1
fi

mkdir -p "$HOME/logs"
LOG="$HOME/logs/nav_$(date +%Y%m%d_%H%M%S).log"
echo "Arrancando navegacion  (mapa: $MAPA, optix: $OPTIX)"
echo "Log completo: $LOG"

ros2 launch tlaloc_navegacion navegacion.launch.py mapa:="$MAPA" optix:="$OPTIX" >"$LOG" 2>&1 &
LAUNCH_PID=$!

BRAZO_PID=""
CAM_PID=""
TRI_PID=""
LIVE_PID=""
cerrar() {
    echo; echo "Cerrando navegacion, brazo y camara..."
    [ -n "${AVISOS_PGID:-}" ] && kill -- -"$AVISOS_PGID" 2>/dev/null
    for P in "$LIVE_PID" "$TRI_PID" "$CAM_PID" "$BRAZO_PID" "$LAUNCH_PID"; do
        [ -n "$P" ] && kill -INT -- -"$P" 2>/dev/null
    done
    # Espera hasta 15 s a que cierren solos (cierre limpio = sin memoria trabada)
    local PROPIO="$PATRON_TLALOC"
    [ -n "$CAM_PID" ] && PROPIO="$PATRON_TLALOC|$PATRON_CAM"
    for _ in $(seq 1 30); do pgrep -f "$PROPIO" >/dev/null || break; sleep 0.5; done
    if pgrep -f "$PROPIO" >/dev/null; then
        echo "     Algunos nodos no cerraron: se fuerzan."
        pkill -9 -f "$PROPIO" 2>/dev/null; sleep 1
    fi
    limpiar_shm_si_libre
    echo "Listo. Log: $LOG"
    exit 0
}
trap cerrar INT TERM

# Esperar a que los dos lifecycle managers (localizacion y navegacion) esten activos.
fin=$((SECONDS + ESPERA_NAV_S))
while [ $SECONDS -lt $fin ]; do
    if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
        echo "[X] La navegacion se cerro sola. Ultimas lineas del log:"; tail -20 "$LOG"; exit 1
    fi
    n=$(grep -c "Managed nodes are active" "$LOG" 2>/dev/null)
    [ "${n:-0}" -ge 2 ] && break
    sleep 1
done
if [ "${n:-0}" -lt 2 ]; then
    echo "[X] Nav2 no quedo activo en ${ESPERA_NAV_S} s. Ultimas lineas del log:"; tail -20 "$LOG"
    cerrar
fi
echo "[OK] Nav2 activo."

# --- Brazo: arranca el nodo, pinza cerrada + homing + pose de trabajo -------------
# Se hace despues de Nav2 para que el paro de emergencia (status_bridge) ya este activo.
BRAZO_OK="true"
if [ "$BRAZO" = "true" ]; then
    BRAZO_OK="false"
    LOG_BRAZO="$HOME/logs/brazo_$(date +%Y%m%d_%H%M%S).log"
    if [ ! -e "$PUERTO_BRAZO" ]; then
        echo "[X] No esta conectado el brazo ($PUERTO_BRAZO). Revisa el USB de la tarjeta del brazo."
    else
        echo "Arrancando el brazo (log: $LOG_BRAZO)"
        ros2 run tlaloc_navegacion brazo_nxp --ros-args -p puerto:="$PUERTO_BRAZO" \
            -p permitir_cmd_texto:=true >"$LOG_BRAZO" 2>&1 &
        BRAZO_PID=$!
        fin=$((SECONDS + 30))
        until timeout 5 ros2 service type /cobot/inicializar >/dev/null 2>&1; do
            if ! kill -0 "$BRAZO_PID" 2>/dev/null || [ $SECONDS -ge $fin ]; then break; fi
            sleep 1
        done
        if ! kill -0 "$BRAZO_PID" 2>/dev/null; then
            echo "[X] El nodo del brazo se cerro. Ultimas lineas:"; tail -15 "$LOG_BRAZO"
        else
            # 30-nov: NO repetir el homing si el brazo ya tiene referencia: empezar el homing
            # con una articulacion ya sobre su sensor la hizo chocar (sobrecorriente del motor 1).
            # brazo_nxp revisa al arrancar si la NXP ya tiene homing (referencias + angulos).
            EST=""
            for _ in 1 2 3; do
                EST=$(timeout 15 ros2 topic echo /cobot/estado --once 2>/dev/null)
                [ -n "$EST" ] && break
            done
            if [ -z "$EST" ]; then
                echo "[X] El brazo no publica su estado: NO se hace homing por seguridad. Ultimas lineas:"
                tail -10 "$LOG_BRAZO"; r="success=False"
            elif echo "$EST" | grep -q -E "homing=True|homing_nxp=True"; then
                echo "Brazo: YA tiene homing -> solo cierra la pinza y va a la pose de trabajo."
                timeout 30 ros2 service call /cobot/pinza_cerrar std_srvs/srv/Trigger >/dev/null 2>&1
                r=$(timeout 180 ros2 service call /cobot/trabajo std_srvs/srv/Trigger 2>&1)
            else
                echo "Brazo: cerrando pinza, homing y pose de trabajo (puede tardar unos minutos)..."
                echo "      Mantente junto al interruptor de 24 V del brazo."
                echo "      ANTES revisa que el brazo este en reposo o en trabajo, lejos de sus sensores."
                r=$(timeout "$ESPERA_HOMING_S" ros2 service call /cobot/inicializar std_srvs/srv/Trigger 2>&1)
            fi
            echo "      $(echo "$r" | grep -o "message='[^']*'" | head -1)"
            if ! brazo_en_trabajo && echo "$r" | grep -q "INCOMPLETO"; then
                echo "      Quedo INCOMPLETO fuera de la pose de trabajo: se reintenta una vez."
                r=$(timeout 180 ros2 service call /cobot/trabajo std_srvs/srv/Trigger 2>&1)
                echo "      $(echo "$r" | grep -o "message='[^']*'" | head -1)"
            fi
            # Basta con estar en la pose de trabajo (+-3 grados), aunque el firmware diga
            # INCOMPLETO por unas decimas de grado en la muneca.
            if brazo_en_trabajo; then
                BRAZO_OK="true"
                echo "[OK] Brazo en pose de trabajo."
            else
                echo "[X] El brazo NO quedo en pose de trabajo. Ultimas lineas del brazo:"
                tail -15 "$LOG_BRAZO"
            fi
        fi
    fi
fi

# --- Camara (30-nov): camara + triangulacion para la rutina ---------------------------
if [ "$CAMARA" = "true" ]; then
    if pgrep -f "$PATRON_CAM|triangulation_node" >/dev/null; then
        echo "[i] La camara ya estaba corriendo en otra terminal: no se arranca otra."
    elif ! ros2 pkg prefix hw03_camera >/dev/null 2>&1 || ! ros2 pkg prefix hw_triangulation >/dev/null 2>&1; then
        echo "[!] No encuentro hw03_camera o hw_triangulation (~/hw03_ws). Sigo sin camara."
    else
        LOG_CAM="$HOME/logs/camara_$(date +%Y%m%d_%H%M%S).log"
        echo "Arrancando la camara y la triangulacion (log: $LOG_CAM)"
        ros2 launch hw03_camera camera.launch.py >"$LOG_CAM" 2>&1 &
        CAM_PID=$!
        ros2 launch hw_triangulation triangulation.launch.py >>"$LOG_CAM" 2>&1 &
        TRI_PID=$!
        sleep 5   # la camara tarda unos segundos en abrir
        # 2-dic: el nodo de la camara fija la exposicion solo (250 / 4660 K / ganancia 43) y se
        # RECONECTA si el USB se cae; ya no hace falta lock_camera.sh aqui.
        if timeout 25 ros2 topic hz /camera/image_raw 2>/dev/null | grep -q -m1 "average rate"; then
            echo "[OK] Camara con imagen ($(grep -a -o 'Camara abierta: [^ ]*' "$LOG_CAM" | tail -1 | cut -d' ' -f3))."
            grep -a -E "Exposicion fija|Exposicion: no se pudo" "$LOG_CAM" | tail -1 | sed 's/.*\]: /     /'
            grep -a "Fondo . cargado" "$LOG_CAM" | sed 's/^/     /'
        else
            echo "[!] La camara no manda imagen todavia (se sigue buscando sola). Revisa el USB. Log: $LOG_CAM"
        fi
        # 2-dic: vista en vivo para el navegador (puerto 8766 de la NUC, solo local)
        ros2 run hw_triangulation live_view --ros-args -p overlay:=none >>"$LOG_CAM" 2>&1 &
        LIVE_PID=$!
        echo "     Vista en vivo: en tu laptop  ssh -N -L 8766:127.0.0.1:8766 ciberfisicos1@10.43.94.69"
        echo "                    y abre  http://localhost:8766"
    fi
fi

if [ "$BRAZO_OK" = "true" ]; then
    armar || echo "     Puedes reintentar en otra terminal con:  ~/tlaloc_nav.sh armar"
else
    echo "[!] El robot queda BLOQUEADO (no se arma) porque el brazo no esta en pose de trabajo."
    echo "    Ctrl+C para cerrar todo y volver a intentar."
fi

echo
echo "Avisos importantes (Ctrl+C para cerrar todo):"
echo "  - Si sale FAULT: en otra terminal corre  ~/tlaloc_nav.sh armar"
echo "  - Para apagar: sujeta el brazo y en otra terminal corre  ~/tlaloc_nav.sh soltar"
echo "  - Rutina:  ros2 service call /rutina/ciclo std_srvs/srv/Trigger   (detener: /rutina/detener)"
echo "-----------------------------------------------------------------"
tail -n 0 -F "$LOG" ${LOG_BRAZO:+"$LOG_BRAZO"} 2>/dev/null | grep --line-buffered -a -E \
    "RUTINA|FAULT|ARMED|BLOCKED|STALE|INVALID|SIN_DATO|intermitente|tolerancia|recuperada|LOCALIZACION|Bateria|Goal succeeded|Goal failed|aborted|ERROR|died|CHOQUE|ALERTA|PARO|NO POSIBLE|INCOMPLETO" &
AVISOS_PGID=$(jobs -p | tail -1)
wait "$LAUNCH_PID"
[ -n "${AVISOS_PGID:-}" ] && kill -- -"$AVISOS_PGID" 2>/dev/null
echo "[!] La navegacion termino. Log: $LOG"
