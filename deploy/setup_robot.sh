#!/usr/bin/env bash
# Runs ON the Raspberry Pi (called by ./robot.sh setup). Safe to run again.
set -euo pipefail
cd "$(dirname "$0")/.."
DIR="$(pwd)"
ME="$(id -un)"
SERVICE=raspitank

echo "== RaspiTank: configurazione in $DIR (utente $ME)"

# picamera2 / libcamera / numpy come from apt on Raspberry Pi OS; the venv sees them.
if command -v apt-get >/dev/null; then
  echo "-- pacchetti di sistema"
  sudo apt-get install -y python3-venv python3-picamera2 i2c-tools >/dev/null || echo "   (apt non ha installato tutto: continuo)"
fi

if [ ! -x .venv/bin/python ]; then
  echo "-- creo la venv (.venv, con --system-site-packages per picamera2)"
  python3 -m venv --system-site-packages .venv
fi
echo "-- dipendenze Python"
.venv/bin/pip install -q --upgrade pip
.venv/bin/pip install -q -r requirements.txt
sha1sum requirements.txt > .requirements.sha1

echo "-- servizio systemd ($SERVICE)"
sudo tee /etc/systemd/system/$SERVICE.service >/dev/null <<EOF
[Unit]
Description=RaspiTank robot server (GUI on port 5000)
After=network-online.target
Wants=network-online.target

[Service]
User=$ME
WorkingDirectory=$DIR
ExecStart=$DIR/.venv/bin/python main.py
Restart=on-failure
RestartSec=2
Environment=PYTHONUNBUFFERED=1
TimeoutStopSec=8

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable $SERVICE >/dev/null

# --- checks (reported, never changed silently)
for g in i2c gpio video; do
  id -nG "$ME" | grep -qw "$g" || echo "!! l'utente $ME non è nel gruppo '$g': sudo usermod -aG $g $ME (poi riavvia)"
done
[ -e /dev/i2c-1 ] || echo "!! I2C spento: abilitalo con 'sudo raspi-config' > Interface Options > I2C"
CONFIG=/boot/firmware/config.txt; [ -f "$CONFIG" ] || CONFIG=/boot/config.txt
if ! grep -q '^dtparam=i2c_arm_baudrate=400000' "$CONFIG" 2>/dev/null; then
  echo "-- consiglio: bus I2C a 400 kHz (IMU + 3 laser sullo stesso bus). Aggiungi a $CONFIG:"
  echo "     dtparam=i2c_arm_baudrate=400000"
fi
if command -v ss >/dev/null && ss -ltnp 2>/dev/null | grep -q ':5000 ' && ! systemctl is-active --quiet $SERVICE; then
  echo "!! la porta 5000 è già occupata (una copia vecchia avviata a mano?): fermala prima di avviare il servizio"
fi

sudo systemctl restart $SERVICE
echo "== Fatto. Il server parte anche all'accensione del robot."
echo "   Dal Mac: ./robot.sh gui   (oppure ./robot.sh per deploy + GUI)"
