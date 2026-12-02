#!/usr/bin/env python3
"""RaspiTank: robot server with web GUI (video, sensors, driving, live map).

    python3 main.py          # on the Raspberry Pi (real hardware)
    python3 main.py --sim    # anywhere: simulated robot in a virtual apartment
"""
import argparse
import logging
import signal
import threading

from raspi_tank.config import server as server_conf
from raspi_tank.robot import Robot
from raspi_tank.web import WebServer


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sim', action='store_true', help='simulated robot instead of the hardware')
    ap.add_argument('--host', default=server_conf['host'])
    ap.add_argument('--port', type=int, default=server_conf['port'])
    ap.add_argument('--fresh', action='store_true',
                    help='start with an empty map instead of restoring the last session')
    ap.add_argument('-v', '--verbose', action='store_true')
    args = ap.parse_args()

    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format='%(asctime)s %(levelname)-7s %(name)-10s %(message)s', datefmt='%H:%M:%S')
    logging.getLogger('aiohttp').setLevel(logging.WARNING)

    robot = Robot(sim=args.sim, persist=not args.fresh)
    robot.start()
    server = WebServer(robot, host=args.host, port=args.port)
    server.start()

    done = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: done.set())   # systemctl stop / restart
    signal.signal(signal.SIGINT, lambda *_: done.set())    # Ctrl-C
    while not done.wait(0.5):
        pass

    server.stop()
    robot.stop()


if __name__ == '__main__':
    main()
