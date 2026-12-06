#!/usr/bin/env bash
# Instala la configuracion TLS + usuarios + ACL de Mosquitto en la NUC.
# Uso:  sudo bash instalar_broker.sh
# Si Mosquitto no arranca con la nueva configuracion, se restaura la anterior.
set -euo pipefail

[ "$(id -u)" -eq 0 ] || { echo "Ejecuta con sudo: sudo bash $0"; exit 1; }
DIR="$(cd "$(dirname "$0")" && pwd)/broker"
TS="$(date +%Y%m%d_%H%M%S)"
RESPALDO="/etc/mosquitto/respaldo_$TS"

echo "== Revisando requisitos (Parte A)"
for f in /etc/mosquitto/certs/ca.crt /etc/mosquitto/certs/server.crt \
         /etc/mosquitto/certs/server.key /etc/mosquitto/passwd; do
  [ -f "$f" ] || { echo "Falta $f. Haz primero la Parte A."; exit 1; }
done
for u in tlaloc nuc celda; do
  grep -q "^$u:" /etc/mosquitto/passwd || { echo "Falta el usuario '$u' en /etc/mosquitto/passwd"; exit 1; }
done

echo "== Respaldo en $RESPALDO"
mkdir -p "$RESPALDO"
cp -a /etc/mosquitto/conf.d "$RESPALDO/"
[ -f /etc/mosquitto/acl ] && cp -a /etc/mosquitto/acl "$RESPALDO/"

echo "== Instalando archivos"
install -m 644 "$DIR/tlaloc.conf" /etc/mosquitto/conf.d/tlaloc.conf
install -o mosquitto -g mosquitto -m 600 "$DIR/acl" /etc/mosquitto/acl
install -m 644 "$DIR/99-mosquitto-nonlocal-bind.conf" /etc/sysctl.d/99-mosquitto-nonlocal-bind.conf
sysctl -q -p /etc/sysctl.d/99-mosquitto-nonlocal-bind.conf
mkdir -p /etc/systemd/system/mosquitto.service.d
install -m 644 "$DIR/override.conf" /etc/systemd/system/mosquitto.service.d/override.conf
systemctl daemon-reload

echo "== Reiniciando Mosquitto"
systemctl restart mosquitto || true
sleep 3
if systemctl is-active --quiet mosquitto; then
  echo "OK: Mosquitto activo"
  ss -ltn | grep -E ':(1883|8883)\b' || true
else
  echo "ERROR: Mosquitto no arranco. Restaurando configuracion anterior..."
  journalctl -u mosquitto -n 20 --no-pager || true
  tail -n 20 /var/log/mosquitto/mosquitto.log 2>/dev/null || true
  rm -rf /etc/mosquitto/conf.d
  cp -a "$RESPALDO/conf.d" /etc/mosquitto/conf.d
  if [ -f "$RESPALDO/acl" ]; then cp -a "$RESPALDO/acl" /etc/mosquitto/acl; else rm -f /etc/mosquitto/acl; fi
  systemctl restart mosquitto || true
  exit 1
fi
