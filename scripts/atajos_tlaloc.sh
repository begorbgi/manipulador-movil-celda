# atajos_tlaloc.sh - Atajos para la terminal de la NUC (se carga desde ~/.bashrc).
#   brazo <comando>   manda un comando de texto al brazo y ESPERA a que termine
#   pose A | pose B   poses de las fotos (por ANGULOS: no dependen del TCP del firmware)
#   snap <etiqueta>   debug_snapshot del nodo de la camara + registro.txt
#   rutina <paso>     pasos de la rutina automatica (rutina ciclo, rutina detener, ...)
# Requiere que tlaloc_nav.sh este corriendo (brazo_nxp con permitir_cmd_texto).
set +u
source /opt/ros/jazzy/setup.bash
[ -f ~/tlaloc_ws/install/setup.bash ] && source ~/tlaloc_ws/install/setup.bash
[ -f ~/hw03_ws/install/setup.bash ] && source ~/hw03_ws/install/setup.bash
export ROS_DOMAIN_ID=37
[ -n "${SSH_CLIENT:-}" ] && export ROS_STATIC_PEERS=${SSH_CLIENT%% *}

INC=33   # inclinacion de la pinza para las fotos (grados hacia abajo)

brazo() {
  local LOG; LOG=$(ls -t ~/logs/brazo_*.log 2>/dev/null | head -1)
  [ -z "$LOG" ] && { echo ">>> no hay log del brazo: ¿esta corriendo tlaloc_nav.sh?"; return 1; }
  local N; N=$(wc -l < "$LOG")
  ros2 topic pub --once /cobot/cmd std_msgs/msg/String "{data: '$*'}" >/dev/null
  for i in $(seq 1 240); do tail -n +$((N+1)) "$LOG" | grep -q "Comando de texto" && break; sleep 0.5; done
  tail -n +$((N+1)) "$LOG" | grep -a -E "NXP:|Comando de texto" | grep -v MOVIENDO | tail -7
}

pose() {
  local out
  case "$1" in
    A) echo "1/3 moviendo a A..."; out=$(brazo q 0.096 -59.525 -76.530) ;;
    B) echo "1/3 moviendo a B..."; out=$(brazo q 0.096 -70.445 -99.637) ;;
    *) echo "uso: pose A | pose B"; return 1 ;;
  esac
  echo "$out" | grep -q -E "MOVE\] OK|ya esta ahi" || { echo "$out"; echo ">>> NO SE MOVIO: NO SE INCLINA"; return 1; }
  echo "2/3 inclinando la pinza $INC grados..."
  brazo paralelo off >/dev/null
  brazo multi 4 $INC >/dev/null
  echo "3/3 listo:"
  mkdir -p ~/triangulation_debug
  echo "=== POSE $1 INC=$INC $(date +%H:%M:%S) ===" >> ~/triangulation_debug/poses_brazo.txt
  brazo donde | grep -o "q = .*" | tail -1 | tee -a ~/triangulation_debug/poses_brazo.txt
}

# rutina <paso>: ciclo | ir_recoger | recoger | ir_ur3 | dejar | ir_inicio | fotos |
#                calibrar_fondos | calibrar_referencia | detener
rutina() {
  [ -z "${1:-}" ] && { echo "uso: rutina ciclo|ir_recoger|recoger|ir_ur3|dejar|ir_inicio|fotos|calibrar_fondos|calibrar_referencia|detener"; return 1; }
  echo "rutina $1 ... (para detener: en OTRA terminal  rutina detener)"
  ros2 service call /rutina/$1 std_srvs/srv/Trigger | grep -o "success=[A-Za-z]*\|message='[^']*'"
}

snap() {
  mkdir -p ~/triangulation_debug
  echo "$(date +%H:%M:%S) $*" >> ~/triangulation_debug/registro.txt
  ros2 service call /triangulation/debug_snapshot std_srvs/srv/Trigger | grep -o "success=[A-Za-z]*"
}
