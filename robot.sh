#!/usr/bin/env bash
# RaspiTank: work on this computer, run on the robot.
#
#   ./robot.sh             deploy + restart + open the GUI   (same as ./robot.sh up)
#   ./robot.sh setup       first time only: venv, dependencies and systemd service on the robot
#   ./robot.sh deploy      copy the code to the robot and restart the server
#   ./robot.sh gui         SSH tunnel + browser on http://localhost:8080
#                          (via localhost the browser also enables the Bluetooth gamepad)
#   ./robot.sh logs        follow the server log
#   ./robot.sh status | restart | stop | start
#   ./robot.sh ssh         shell on the robot
#   ./robot.sh maps        download the saved maps into ./maps
#   ./robot.sh sim         run the simulated robot on this computer
#
# Settings (environment or a .robot.env file next to this script):
#   ROBOT_HOST   ssh host of the robot          (default: raspitank, see ~/.ssh/config)
#   ROBOT_DIR    project folder on the robot    (default: RaspiTankPy, relative to its home)
#   GUI_PORT     local port of the GUI tunnel   (default: 8080)
set -euo pipefail
cd "$(dirname "$0")"
[ -f .robot.env ] && source .robot.env

HOST="${ROBOT_HOST:-raspitank}"
DIR="${ROBOT_DIR:-RaspiTankPy}"
PORT="${GUI_PORT:-8080}"
SERVICE=raspitank
REMOTE_PORT=5000

say() { printf '\033[1;36m→\033[0m %s\n' "$*"; }
die() { printf '\033[1;31m✗\033[0m %s\n' "$*" >&2; exit 1; }

open_url() {
  if command -v open >/dev/null; then open "$1"; elif command -v xdg-open >/dev/null; then xdg-open "$1"; fi
}

check_robot() {
  local err user name
  # accept-new: the first connection records the robot's host key (a changed key is still refused)
  err=$(ssh -o BatchMode=yes -o ConnectTimeout=6 -o StrictHostKeyChecking=accept-new "$HOST" true 2>&1) && return
  user=$(ssh -G "$HOST" 2>/dev/null | awk '/^user /{print $2}')
  name=$(ssh -G "$HOST" 2>/dev/null | awk '/^hostname /{print $2}')
  case "$err" in
    *"Could not resolve"*)
      die "Nessun dispositivo in rete si chiama '$name'. Il robot è acceso e collegato al Wi-Fi?
   Se sì, prova ROBOT_HOST=$name.local ./robot.sh $* oppure metti il suo IP in .robot.env (ROBOT_HOST=192.168.…)" ;;
    *"timed out"*|*"No route"*|*"Host is down"*)
      die "'$name' non risponde. Il robot è acceso e sulla stessa rete di questo computer?" ;;
    *"Connection refused"*)
      die "'$name' è in rete ma SSH è spento: sul robot esegui sudo raspi-config → Interface Options → SSH" ;;
    *"Permission denied"*)
      die "Il robot risponde ma non accetta la chiave di questo computer per l'utente '$user'.
   Copiala con: ssh-copy-id $HOST   (se sul robot l'utente non è '$user', correggi User in ~/.ssh/config)" ;;
    *"IDENTIFICATION HAS CHANGED"*|*"Host key verification failed"*)
      die "La chiave del robot è cambiata (sistema reinstallato?). Se è così: ssh-keygen -R $name" ;;
    *)
      die "SSH verso '$HOST' non riuscito: $err" ;;
  esac
}

sync_code() {
  say "Copio il codice su $HOST:$DIR"
  ssh "$HOST" "mkdir -p '$DIR'"
  # The package is ours entirely: mirror it (removes files deleted here).
  rsync -az --delete --exclude '__pycache__/' --exclude '*.pyc' raspi_tank/ "$HOST:$DIR/raspi_tank/"
  # Top-level files only: nothing else on the robot is touched (maps/, calibration/, venvs...).
  rsync -az main.py requirements.txt robot.sh README.md "$HOST:$DIR/"
  rsync -az deploy/ "$HOST:$DIR/deploy/"
}

# systemctl restart|start|stop of the server: no password after ./robot.sh setup (sudoers rule),
# otherwise sudo asks for it in an interactive session.
service_ctl() {
  ssh "$HOST" "sudo -n systemctl $1 $SERVICE" 2>/dev/null || ssh -t "$HOST" "sudo systemctl $1 $SERVICE"
}

restart_service() {
  say "Riavvio il server sul robot"
  service_ctl restart
  for _ in $(seq 1 30); do
    if ssh "$HOST" "cd '$DIR' && .venv/bin/python -c \"import urllib.request; urllib.request.urlopen('http://127.0.0.1:$REMOTE_PORT/api/state', timeout=1)\"" 2>/dev/null; then
      say "Server attivo"
      return
    fi
    sleep 1
  done
  ssh "$HOST" "journalctl -u $SERVICE -n 40 --no-pager" || true
  die "Il server non risponde: vedi il log qui sopra (./robot.sh logs)"
}

cmd_setup() {
  check_robot setup
  sync_code
  say "Configuro il robot (venv, dipendenze, servizio systemd): può chiedere la password di sudo"
  ssh -t "$HOST" "cd '$DIR' && bash deploy/setup_robot.sh"
}

cmd_deploy() {
  check_robot deploy
  ssh "$HOST" "test -x '$DIR/.venv/bin/python'" || die "Prima volta? Esegui ./robot.sh setup"
  sync_code
  # reinstall dependencies only when requirements.txt changed
  ssh "$HOST" "cd '$DIR' && (sha1sum -c --status .requirements.sha1 2>/dev/null || (echo '→ requirements.txt cambiato: pip install' && .venv/bin/python -m pip install -q -r requirements.txt && sha1sum requirements.txt > .requirements.sha1))"
  restart_service
}

cmd_gui() {
  check_robot gui
  say "GUI su http://localhost:$PORT  (Ctrl-C per chiudere)"
  (sleep 1.5; open_url "http://localhost:$PORT") &
  ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -L "$PORT:localhost:$REMOTE_PORT" "$HOST"
}

cmd_sim() {
  if [ ! -x .venv/bin/python ]; then
    say "Creo la venv locale"
    python3 -m venv .venv
    .venv/bin/pip install -q -r requirements-dev.txt
  fi
  # (not 5000: on macOS that port is taken by the AirPlay receiver)
  say "Simulatore su http://localhost:8000  (Ctrl-C per chiudere)"
  (sleep 2.5; open_url "http://localhost:8000") &
  exec .venv/bin/python main.py --sim --port 8000
}

case "${1:-up}" in
  up)       cmd_deploy; cmd_gui ;;
  setup)    cmd_setup ;;
  deploy)   cmd_deploy ;;
  gui)      cmd_gui ;;
  logs)     check_robot logs; ssh -t "$HOST" "journalctl -u $SERVICE -f -n 60" ;;
  status)   check_robot status; ssh "$HOST" "systemctl status $SERVICE --no-pager -n 20" || true ;;
  restart)  check_robot restart; restart_service ;;
  stop)     check_robot stop; service_ctl stop ;;
  start)    check_robot start; service_ctl start ;;
  ssh)      exec ssh -t "$HOST" "cd '$DIR' 2>/dev/null; exec \$SHELL -l" ;;
  maps)     check_robot maps; mkdir -p maps; rsync -av "$HOST:$DIR/maps/" maps/ ;;
  sim)      cmd_sim ;;
  -h|--help|help) sed -n '2,20p' "$0" | sed 's/^# \{0,1\}//' ;;
  *)        die "Comando sconosciuto: $1 (./robot.sh help)" ;;
esac
