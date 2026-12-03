# RaspiTank

Tank robot su Raspberry Pi 4. Lo guidi dal browser con tastiera o controller Bluetooth, vedi camera e
sensori in tempo reale, e mentre giri costruisce una mappa "stile lidar" dell'ambiente.

- **GUI web**: video, mappa live, distanze, orizzonte artificiale, bussola, stato guida
- **Guida**: frecce/WASD, controller Bluetooth (Gamepad API), pulsanti a schermo; velocità analogica (PWM)
- **IMU ICM-20948 o MPU-9250** (riconosciuto da solo): yaw/pitch/roll con filtro Madgwick (giroscopio + accelerometro + magnetometro)
- **Ventola**: Auto / On / Off dalla barra in alto; in Auto segue la temperatura della CPU
- **Mappa**: griglia di occupazione dai 3 laser VL53L1X del paraurti + posa del robot; scansione 360° automatica
- **Navigazione**: punti obiettivo sulla mappa, percorsi che evitano gli ostacoli, piani come
  "vai ad A, aspetta 15 s, vai a B, torna ad A", con avviso prima di partire se il percorso è a rischio
- **Sessione persistente**: mappa, posizione e punti restano anche dopo un riavvio o un deploy
- **Un'unica WebSocket** per comandi, telemetria (20 Hz), mappa e video, senza richieste HTTP per comando
- **Simulatore**: tutto gira anche sul Mac, con un appartamento virtuale (`--sim`)
- **Deploy dal Mac**: `./robot.sh` copia il codice, riavvia il server sul robot e apre la GUI

## Avvio rapido

### Sul Mac, senza robot (simulatore)

```bash
./robot.sh sim                     # crea .venv se serve, poi apre http://localhost:8000
```

### Sul robot, dal Mac

Il robot è raggiungibile come `raspitank` (vedi `~/.ssh/config`); per un altro nome usa
`ROBOT_HOST=raspitank.local ./robot.sh ...` oppure scrivilo in `.robot.env`.

```bash
./robot.sh setup     # solo la prima volta: I2C, venv, dipendenze, servizio systemd sul robot
./robot.sh           # da qui in poi: copia il codice, riavvia il server, apre la GUI
```

| Comando | Cosa fa |
|---|---|
| `./robot.sh` | deploy + riavvio + GUI |
| `./robot.sh deploy` | copia il codice (rsync) e riavvia il server; `pip install` solo se cambia `requirements.txt` |
| `./robot.sh gui` | tunnel SSH e browser su `http://localhost:8080` |
| `./robot.sh logs` | log del server in tempo reale |
| `./robot.sh status / restart / stop / start` | gestione del servizio `raspitank` |
| `./robot.sh maps` | scarica le mappe salvate in `./maps` |
| `./robot.sh ssh` | shell sul robot nella cartella del progetto |

Il server gira come servizio systemd: riparte da solo se va in errore e all'accensione del robot.
Il setup chiede la password di sudo una volta. Da lì in poi deploy, `restart`, `stop` e `start`
non la chiedono: il setup crea `/etc/sudoers.d/raspitank`, che permette senza password solo
`systemctl restart/start/stop raspitank`.
Il deploy sincronizza solo `raspi_tank/` e i file principali: mappe, calibrazioni e qualsiasi altra
cosa nella cartella sul robot restano intatte.

Mappa, posizione del robot e punti vengono salvati ogni 30 s e allo spegnimento (`maps/session.npz`,
`maps/nav.json`), e ripristinati all'avvio: un deploy non fa perdere la mappa. Al riavvio il robot si
considera dove l'avevi lasciato; se l'hai spostato a robot spento, usa **Riposiziona** sulla mappa.
Per ripartire da zero c'è **Reset** sulla mappa (oppure `python main.py --fresh`).

**Perché il tunnel su localhost:** i browser abilitano il controller (Gamepad API) solo su HTTPS o
`localhost`. Con `./robot.sh gui` la GUI è su `localhost:8080`, quindi il controller funziona. La GUI
resta raggiungibile anche direttamente su `http://raspitank:5000` (tastiera e telefono vanno; il
controller no).

## Comandi

| | Tastiera | Controller (layout standard Xbox/PlayStation) |
|---|---|---|
| Avanti / indietro | ↑ ↓ o W S | stick sinistro, oppure grilletti RT / LT |
| Sterzo | ← → o A D | stick destro (o sinistro) |
| Lento | Shift | — |
| Stop + annulla automatismi | Spazio | B / Cerchio |
| Scansione 360° | R | Y / Triangolo |
| Velocità massima ± | + / − | LB / RB |

Sicurezza:
- se la GUI smette di mandare comandi (rete, scheda chiusa) il robot si ferma entro 0.4 s;
- se uno dei tre laser vede un ostacolo sulla traiettoria del robot a meno di 25 cm dal paraurti,
  l'avanzamento è bloccato, ma puoi girare e fare retromarcia. Un muro di lato, fuori dalla
  traiettoria, non blocca;
- se il loop dei sensori si blocca, i motori si fermano.

## Hardware e configurazione

Tutto è in `raspi_tank/config.py`.

| Dispositivo | Collegamento |
|---|---|
| TCA9548A | I2C del Pi |
| IMU ICM-20948 (o MPU-9250/6500) | al posto del vecchio MPU-6050, stessi fili: canale 3 del TCA, indirizzo 0x68 (0x69 con AD0 alto) |
| VL53L1X sul paraurti: destro (−30°) / centrale / sinistro (+30°) | canali 4 / 5 / 6 del TCA |
| Ventola (tramite transistor) | GPIO 14, pin 8: alto = accesa (`fan.active_high`) |
| Driver motori (L298N) | sinistro EN 13, IN 26/19; destro EN 21, IN 16/20 (EN in PWM) |

Da verificare sul robot la prima volta:

1. **Motori**: `swap_sides: True` mantiene il comportamento di sterzo che avevi sistemato in
   `move_left`/`move_right`. Se gira al contrario metti `False`; se un cingolo va al contrario usa
   `invert_left` / `invert_right`. `min_duty` è il duty minimo sotto cui i cingoli non si muovono.
2. **Assi dell'IMU**: `imu.axis_map` dice come è montato il chip. Con la GUI aperta, alza il muso
   del robot: il *beccheggio* deve aumentare. Alza il lato sinistro: il *rollio* deve aumentare. Gira
   il robot a sinistra: lo *yaw* deve aumentare. Se no, cambia `axis_map` (esempi nel file).
3. **Posizione dei laser**: `lasers.mounts` dà, per ogni laser, x avanti e y a sinistra in metri
   dal centro del robot e l'angolo in gradi. Ora vale: paraurti 10 cm davanti al centro, laterali
   a ±5 cm girati di ±30°. Misura i valori veri: servono a mappa e protezione ostacoli.
   `safety.path_half_width_m` è metà della larghezza del robot più un margine: è la corsia che i
   laser controllano davanti.

L'IMU viene riconosciuta all'avvio. ICM-20948: driver `sensors/icm20948.py`, magnetometro AK09916.
Famiglia MPU: driver `sensors/mpu9250.py`, magnetometro AK8963; accetta anche MPU-6500 o MPU-6050
(alcuni moduli venduti come "9250" lo sono), che lavorano senza magnetometro. Il chip trovato è
scritto nella GUI, sotto la bussola. In entrambi i casi il magnetometro è letto in modalità bypass.

Ventola: in Auto si accende quando la CPU arriva a 60 °C e si spegne quando scende a 50 °C
(`fan.on_c` / `fan.off_c`); On e Off la comandano a mano fino al prossimo riavvio del server.

Se all'avvio il log dice che l'IMU non risponde sul canale 3, controlla due pin del modulo: AD0
scollegato o a massa dà l'indirizzo 0x68; su alcuni moduli NCS va collegato a VCC, altrimenti il
chip non risponde in I2C.

Consigliato: bus I2C a 400 kHz (`dtparam=i2c_arm_baudrate=400000` in `/boot/firmware/config.txt`),
perché IMU a 100 Hz e 3 laser a 20 Hz condividono lo stesso bus.

## Calibrazioni (pannello "Direzione" della GUI)

Si fanno una volta; vengono salvate sul robot in `calibration/`.

1. **Giroscopio** (3 s, robot fermo). Viene comunque misurato a ogni avvio e corretto quando il robot è fermo.
2. **Magnetometro**: il robot fa un giro su se stesso a impulsi, lontano da metalli. I campioni vengono
   presi solo nelle pause a motori spenti, perché la corrente dei motori disturba il campo.
3. **Velocità**: robot di fronte a un muro dritto tra 50 cm e 2.5 m. Avanza di circa 20 cm, misura e torna.
   È la calibrazione più importante per la navigazione. In seguito il robot continua ad aggiornare
   la velocità quando ha davanti un muro dritto (batteria che cala, pavimenti diversi). L'incertezza
   è indicata sulla mappa (`v 0.24 m/s ±2%`).

## Come funziona la mappa

- **Direzione**: dall'IMU. Il magnetometro corregge lo yaw solo a motori fermi e solo se il campo
  è plausibile; in marcia lavora il giroscopio. Senza calibrazione del magnetometro la direzione è
  relativa e deriva lentamente.
- **Posizione**: il robot non ha encoder. La distanza percorsa viene da comando × velocità calibrata,
  corretta dal laser frontale: andando dritto, la variazione della distanza dal muro davanti è lo
  spostamento reale. Un filtro di Kalman pesa modello e laser, scarta le letture anomale (una persona
  che passa) e ignora le superfici troppo oblique.
- **Mappa**: ogni lettura dei laser libera le celle lungo il cono e segna l'ostacolo in fondo
  (griglia di occupazione log-odds, celle da 5 cm). I tre laser guardano avanti e in diagonale,
  quindi mentre avanzi le pareti di lato entrano poco nella mappa. La **scansione 360°** (R) fa
  ruotare il robot su se stesso per una "ripresa lidar" completa del punto in cui si trova:
  fanne una in ogni stanza.

Nel simulatore, dopo le calibrazioni, una scansione e circa 2.2 m di percorso con quattro curve, la
posizione stimata sbaglia di 1–7 cm e la direzione di 2° al massimo. I muri mappati stanno a
4–5 cm da quelli veri (mediana). Su tutta la casa l'errore di posizione cresce con i metri
percorsi: per una mappa precisa di più stanze servono encoder sui cingoli o un lidar 2D. Un lidar
si collega senza toccare la mappa, che accetta già raggi in qualsiasi direzione; gli encoder vanno
inseriti nella stima della posa (`mapping/pose.py`).

Salva la mappa con **Salva** (sul robot, in `maps/`, file `.npz` + `.png`) e scaricala con
`./robot.sh maps`, oppure con **PNG** dalla GUI.

## Navigazione e piani

1. **Punti**: sulla mappa premi **＋ Punto** e clicca dove vuoi il punto (A, B, C…). Cliccando un
   punto puoi mandarci il robot (**Vai qui**), rinominarlo ("Cucina") o eliminarlo. L'elenco è anche
   nel pannello **Punti** in fondo alla pagina.
2. **Vai a**: il robot calcola il percorso sulla mappa (A\* su celle da 10 cm). Tiene conto del suo
   ingombro e preferisce passare nel mezzo di corridoi e porte. Lungo la strada ricalcola il percorso
   ogni 2 s, perché la mappa cresce, e se un ostacolo blocca la strada. Se resta bloccato per 20 s
   si ferma.
3. **Piani**: nel pannello **Piani** premi **Nuovo piano**. I passi possono essere *vai a un punto*,
   *attendi N secondi* o *scansione 360°*, con l'opzione *ripeti di continuo*. **Salva e avvia** lo
   fa partire. Il riquadro sulla mappa mostra il passo in corso e i metri che mancano.

**Prima di partire** il robot controlla ogni tratto del percorso. Se c'è qualcosa di rischioso apre
una finestra con gli avvisi e disegna il percorso in giallo sulla mappa. Parte solo se confermi.
Gli avvisi possibili:
- **mappa incompleta**: parte del percorso passa in zone non esplorate (lì il robot va più piano e
  ricalcola mentre le scopre);
- l'obiettivo è in una zona non ancora esplorata;
- **passaggio stretto**: c'è poco spazio fra il robot e gli ostacoli;
- l'obiettivo è dentro un ostacolo, quindi viene spostato;
- **tragitto lungo**: la posizione accumula errore;
- **piano ripetuto**: a ogni giro la posizione accumula altro errore;
- **velocità dei cingoli poco nota**: non hai mai fatto "Calibra velocità".

Un comando manuale (tastiera, controller) o **STOP** annullano subito navigazione e piano.

Limiti da conoscere:
- I laser vedono solo all'altezza del paraurti: piani di tavoli, mensole e gambe sottili possono
  non comparire in mappa.
- Senza encoder la posizione deriva. Nel simulatore, con la velocità calibrata, dopo circa 15 m fra
  soggiorno e cucina l'errore è di 3–11 cm; sul robot vero sarà maggiore. Per lunghi giri ripetuti
  serviranno encoder o un lidar.

## Struttura

```
main.py                     avvio: python main.py [--sim] [--port N] [--fresh]
robot.sh                    deploy / GUI / log dal Mac
deploy/setup_robot.sh       configurazione del Raspberry (chiamato da ./robot.sh setup)
raspi_tank/
  config.py                 configurazione
  robot.py                  collega i componenti (hardware o simulazione) e avvia i thread
  drive.py                  unico proprietario dei motori: dead-man, sicurezza, rampe, task automatici
  fan.py                    ventola sul GPIO: auto (temperatura CPU) / on / off
  motors/motor.py           PWM + direzione (L298N)
  sensors/mpu9250.py        driver MPU-9250 + AK8963 a registri
  sensors/icm20948.py       driver ICM-20948 + AK09916, riconoscimento del chip
  sensors/mux.py            multiplexer TCA9548A (verifica che risponda, non blocca il bus)
  sensors/ahrs.py           filtro Madgwick
  sensors/imu.py            calibrazioni, fusione, yaw/pitch/roll
  sensors/laser.py          VL53L1X
  sensors/hub.py            unico thread che usa il bus I2C (IMU 100 Hz + laser)
  mapping/grid.py           griglia di occupazione
  mapping/pose.py           stima della posa senza encoder
  mapping/mapper.py         thread di mappatura, salvataggio
  navigation/planner.py     percorsi (A*) e valutazione dei rischi
  navigation/tasks.py       vai a / attendi / piano (girano nel loop dei motori)
  navigation/navigator.py   punti, piani, controlli prima di partire, thread del pianificatore
  session.py                mappa + posizione salvate e ripristinate fra un avvio e l'altro
  vision/                   camera (Picamera2 / webcam / simulata), QR
  web/server.py             aiohttp + WebSocket (protocollo descritto in testa al file)
  web/static/               GUI (HTML/CSS/JS, nessuna dipendenza esterna)
  sim/                      appartamento virtuale e robot simulato
tests/                      pytest (driver, filtro, guida, mappa, WebSocket end-to-end)
```

## Test

```bash
.venv/bin/pip install -r requirements-dev.txt
.venv/bin/python -m pytest -q
```
