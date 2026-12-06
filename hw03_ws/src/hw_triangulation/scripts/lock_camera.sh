#!/usr/bin/env bash
# Fija exposicion, balance de blancos y enfoque en manual (v4l2-ctl).
# Uso: lock_camera.sh [dispositivo] [exposicion] [temp_blancos] [enfoque] [ganancia]
# Recomendado: anclar los valores que eligio el modo automatico (leerlos con
#   v4l2-ctl -d /dev/video0 -C exposure_time_absolute,gain,white_balance_temperature).
# La Brio 100 no tiene control de enfoque (foco fijo): se omite.
# Los valores por defecto son PLACEHOLDERS: ajustarlos viendo debug_snapshot.
# Solo cambia controles que la camara reporta; imprime los valores finales.
set -u
DEV=${1:-/dev/video0}
EXPOSURE=${2:-250}          # PLACEHOLDER (unidades de 100 us)
WB_TEMP=${3:-4600}          # PLACEHOLDER (K)
FOCUS=${4:-0}               # PLACEHOLDER (solo si la camara tiene enfoque)
GAIN=${5:-}                 # vacio = no tocar la ganancia

if ! command -v v4l2-ctl >/dev/null; then
    echo "ERROR: v4l2-ctl no esta instalado (paquete v4l-utils)." >&2
    exit 1
fi

CTRLS=$(v4l2-ctl -d "$DEV" --list-ctrls)
has() { grep -qE "^\s*$1 " <<<"$CTRLS"; }
set_ctrl() {
    if has "$1"; then
        v4l2-ctl -d "$DEV" --set-ctrl="$1=$2" && echo "set $1=$2"
    else
        echo "omitido: $1 (no existe en $DEV)"
    fi
}

# Primero desactivar automaticos, luego fijar valores.
set_ctrl auto_exposure 1                  # 1 = manual
set_ctrl exposure_dynamic_framerate 0
set_ctrl white_balance_automatic 0
set_ctrl focus_automatic_continuous 0
set_ctrl exposure_time_absolute "$EXPOSURE"
set_ctrl white_balance_temperature "$WB_TEMP"
set_ctrl focus_absolute "$FOCUS"
if [ -n "$GAIN" ]; then set_ctrl gain "$GAIN"; fi

echo "--- Valores actuales ---"
v4l2-ctl -d "$DEV" --list-ctrls | grep -E \
  'auto_exposure|exposure_time_absolute|exposure_dynamic|white_balance|focus|gain'
