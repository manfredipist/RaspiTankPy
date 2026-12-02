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

# A venv stores absolute paths: after the folder moves (e.g. the user was renamed, so its home
# changed) its scripts point nowhere. Recreate it then.
if [ -d .venv ] && ! .venv/bin/pip --version >/dev/null 2>&1; then
  echo "-- la venv esistente non funziona (cartella spostata?): la ricreo"
  rm -rf .venv
fi
if [ ! -x .venv/bin/python ]; then
  echo "-- creo la venv (.venv, con --system-site-packages per picamera2)"
  python3 -m venv --system-site-packages .venv
fi
echo "-- dipendenze Python (la prima volta può volerci qualche minuto)"
.venv/bin/python -m pip install -q --upgrade pip
.venv/bin/python -m pip install -q -r requirements.txt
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

# The Mac restarts the server after every deploy: these three commands, and nothing else, run
# without the sudo password. The rule is checked by visudo before it is installed.
echo "-- sudo senza password solo per: systemctl restart/start/stop $SERVICE"
SYSTEMCTL="$(command -v systemctl)"
RULE="$(mktemp)"
cat > "$RULE" <<EOF
# RaspiTank: ./robot.sh deploy restarts the server from the Mac (written by deploy/setup_robot.sh)
$ME ALL=(root) NOPASSWD: $SYSTEMCTL restart $SERVICE, $SYSTEMCTL start $SERVICE, $SYSTEMCTL stop $SERVICE
EOF
if sudo visudo -cqf "$RULE"; then
  sudo install -m 0440 -o root -g root "$RULE" /etc/sudoers.d/$SERVICE
else
  echo "!! regola sudo non valida, non installata: il deploy chiederà la password"
fi
rm -f "$RULE"

CONFIG=/boot/firmware/config.txt; [ -f "$CONFIG" ] || CONFIG=/boot/config.txt

# The multiplexer, IMU and lasers hang on the ARM I2C bus (GPIO 2/3): nothing works without it.
if [ ! -e /dev/i2c-1 ]; then
  echo "-- abilito I2C (pin GPIO 2/3)"
  if command -v raspi-config >/dev/null; then
    sudo raspi-config nonint do_i2c 0      # 0 = on: edits config.txt and loads the driver now
  else
    grep -q '^dtparam=i2c_arm=on' "$CONFIG" || echo 'dtparam=i2c_arm=on' | sudo tee -a "$CONFIG" >/dev/null
    sudo dtparam i2c_arm=on 2>/dev/null || true
    sudo modprobe i2c-dev || true
  fi
  [ -e /dev/i2c-1 ] || echo "!! I2C abilitato ma /dev/i2c-1 non c'è ancora: riavvia il robot (sudo reboot)"
fi

# --- checks (reported, never changed silently)
for g in i2c gpio video; do
  id -nG "$ME" | grep -qw "$g" || echo "!! l'utente $ME non è nel gruppo '$g': sudo usermod -aG $g $ME (poi riavvia)"
done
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
