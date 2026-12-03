"""Robot: builds and wires every component (real hardware or simulation) and runs their threads."""
import logging
import math
import os
import threading
import time

from raspi_tank.config import (imu as imu_conf, lasers as lasers_conf, mapping as mapping_conf,
                               navigation as nav_conf, safety as safety_conf)
from raspi_tank.drive import (DriveController, GyroCalibrationTask, MagCalibrationTask, ScanTask,
                              SpeedCalibrationTask)
from raspi_tank.fan import Fan
from raspi_tank.mapping import Mapper, PoseEstimator
from raspi_tank.navigation import Navigator
from raspi_tank.sensors import IMU, SensorHub
from raspi_tank.session import Session
from raspi_tank.vision import CameraWorker

log = logging.getLogger('Robot')


def _cpu_temp():
    try:
        with open('/sys/class/thermal/thermal_zone0/temp') as f:
            return round(int(f.read()) / 1000.0, 1)
    except Exception:
        return None


class Robot:
    def __init__(self, sim=False, persist=False):
        """persist: restore the last map, position and points, and keep saving them."""
        self.sim = sim
        self.body = None
        if sim:
            from raspi_tank.sim import world as sim_world
            from raspi_tank.sim.devices import SimBody, SimCameraSource, SimIMUDriver, SimLaser, SimMotor
            self.body = SimBody(sim_world.apartment())
            self.motor = SimMotor(self.body)
            lasers = {name: SimLaser(self.body, name, lasers_conf['mounts'][name]) for name in ('front', 'left', 'right')}
            sim_imu_conf = dict(imu_conf, axis_map=('x', 'y', 'z'), calibration_file='calibration/imu_sim.json')
            self.imu = IMU(SimIMUDriver(self.body), conf=sim_imu_conf)
            camera_source = SimCameraSource(self.body)
        else:
            from raspi_tank.motors import Motor
            from raspi_tank.sensors import build_hardware_sensors
            from raspi_tank.vision import open_camera_source
            self.motor = Motor()
            self.imu, lasers = build_hardware_sensors()
            camera_source = open_camera_source()

        self.hub = SensorHub(self.imu, lasers)
        self.drive = DriveController(self.motor, hub=self.hub, imu=self.imu)
        self.hub.still_fn = self.drive.is_still
        self.hub.motors_fn = self.drive.motors_on
        self.pose = PoseEstimator(self.imu, self.drive)
        self.pose.load_speed('calibration/odometry_sim.json' if sim else 'calibration/odometry.json')
        self.mapper = Mapper(self.pose, self.imu)
        self.grid = self.mapper.grid
        self.pose.incidence_fn = self.grid.incidence
        self.hub.add_listener(self.pose.on_sensor)       # pose first: the mapper uses the corrected pose
        self.hub.add_listener(self.mapper.on_sensor)
        self.camera = CameraWorker(camera_source)
        self.fan = Fan(temp_fn=_cpu_temp, use_gpio=not sim)     # simulated: state only, no GPIO

        maps_dir = mapping_conf.get('maps_dir', 'maps')
        suffix = '_sim' if sim else ''
        self.nav = Navigator(self.grid, self.pose, self.drive, scan_factory=self._scan_task,
                             store_file=os.path.join(maps_dir, 'nav%s.json' % suffix) if persist else None)
        self.session = None
        self.session_info = None
        if persist:
            self.session = Session(os.path.join(maps_dir, 'session%s.npz' % suffix), self.grid, self.pose,
                                   body=self.body, interval_s=mapping_conf.get('autosave_s', 30.0))
            self.session_info = self.session.restore()
            if self.session_info is None:
                self.nav.clear_waypoints()      # they belonged to a map that is gone
        self._threads = []

    def _scan_task(self):
        return ScanTask(self.imu, rate_dps=mapping_conf['scan_rate_dps'])

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        targets = [('SensorHub', self.hub.run), ('Drive', self.drive.run),
                   ('Mapper', self.mapper.run), ('Camera', self.camera.start), ('Planner', self.nav.run),
                   ('Fan', self.fan.run)]
        if self.session is not None:
            targets.append(('Session', self.session.run))
        if self.body is not None:
            targets.insert(0, ('SimBody', self.body.run))
        for name, fn in targets:
            t = threading.Thread(name=name, target=fn, daemon=True)
            t.start()
            self._threads.append(t)
        log.info('Robot started (%s)', 'simulation' if self.sim else 'hardware')

    def stop(self):
        log.info('Stopping robot...')
        self.drive.close()
        self.fan.stop()
        self.nav.stop()
        if self.session is not None:
            self.session.stop()            # final save
        self.camera.stop()
        self.mapper.stop()
        time.sleep(0.1)
        self.hub._stopped = True
        if self.body is not None:
            self.body.stop()
        for t in self._threads:
            t.join(timeout=2.0)
        self.hub.stop()
        cleanup = getattr(self.motor, 'cleanup', None)
        if cleanup:
            cleanup()
        log.info('Robot stopped')

    # ------------------------------------------------------------------ commands from the GUI
    def action(self, name, args=None):
        try:
            return self._action(name, args or {})
        except (ValueError, KeyError, TypeError) as e:
            return {'ok': False, 'error': str(e).strip("'")}

    def _action(self, name, args):
        nav = self.nav
        if name == 'scan360':
            self.drive.start_task(self._scan_task())
        elif name == 'calib_mag':
            if not self.imu.has_mag:
                return {'ok': False, 'error': 'magnetometro non presente (%s)' % self.imu.chip}
            self.drive.start_task(MagCalibrationTask(self.imu))
        elif name == 'calib_speed':
            if self.hub.front is None:
                return {'ok': False, 'error': 'laser frontale non presente'}
            self.drive.start_task(SpeedCalibrationTask(self.hub.front, self.pose))
        elif name == 'calib_gyro':
            self.drive.start_task(GyroCalibrationTask(self.imu))
        elif name == 'cancel':
            self.drive.stop()
        elif name == 'map_reset':
            self.drive.stop()
            self.mapper.reset()
            nav.clear_waypoints()
            if self.body is not None:
                self.body.rebase()
            if self.session is not None:
                self.session.save(force=True)
            return {'ok': True, 'message': 'Mappa azzerata, robot in (0, 0)'}
        elif name == 'map_save':
            return {'ok': True, 'message': 'Mappa salvata: maps/%s' % self.mapper.save()}
        elif name == 'fan':
            self.fan.set_mode(args['mode'])
            return {'ok': True, 'message': 'Ventola: %s' % {'auto': 'automatica', 'on': 'accesa',
                                                            'off': 'spenta'}[self.fan.mode]}
        elif name == 'map_pause':
            self.mapper.enabled = False
        elif name == 'map_resume':
            self.mapper.enabled = True
        # ---- navigation
        elif name == 'wp_add':
            wp = nav.add_waypoint(args['x'], args['y'], args.get('name'))
            return {'ok': True, 'message': 'Punto %s aggiunto' % wp}
        elif name == 'wp_move':
            nav.move_waypoint(args['name'], args['x'], args['y'])
        elif name == 'wp_rename':
            nav.rename_waypoint(args['name'], args['new'])
        elif name == 'wp_delete':
            nav.delete_waypoint(args['name'])
            return {'ok': True, 'message': 'Punto %s eliminato' % args['name']}
        elif name == 'goto':
            return nav.goto(args['target'], bool(args.get('confirm')))
        elif name == 'plan_save':
            plan = nav.save_plan(args['name'], args['steps'], bool(args.get('repeat')))
            return {'ok': True, 'message': 'Piano %s salvato' % plan}
        elif name == 'plan_delete':
            nav.delete_plan(args['name'])
            return {'ok': True, 'message': 'Piano %s eliminato' % args['name']}
        elif name == 'plan_run':
            return nav.run_plan(args['name'], bool(args.get('confirm')))
        elif name == 'set_pose':
            self.drive.stop()
            self.pose.place(float(args['x']), float(args['y']), math.radians(float(args['th'])))
            if self.session is not None:
                self.session.save(force=True)
            return {'ok': True, 'message': 'Robot riposizionato'}
        else:
            return {'ok': False, 'error': 'azione sconosciuta: %s' % name}
        return {'ok': True}

    # ------------------------------------------------------------------ telemetry
    def config(self):
        return {
            'sim': self.sim,
            'mounts': lasers_conf['mounts'],
            'fov_deg': lasers_conf['fov_deg'],
            'max_range_m': lasers_conf['max_range_m'],
            'front_stop_cm': safety_conf['front_stop_cm'],
            'stop_cm': self.drive.stop_cm,
            'imu_chip': self.imu.chip,
            'nav': {'robot_radius_m': nav_conf['robot_radius_m'], 'goal_tolerance_m': nav_conf['goal_tolerance_m']},
            'session': self.session_info,
        }

    def telemetry(self):
        lasers = {name: l.distance for name, l in self.hub.lasers.items()}
        state = {
            't': 'state',
            'pose': self.pose.snapshot(),
            'lasers': lasers,
            'imu': self.imu.snapshot(),
            'drive': self.drive.snapshot(),
            'map': dict(self.grid.stats(), version=self.grid.version, enabled=self.mapper.enabled),
            'sys': {
                'loop_hz': round(self.hub.loop_hz),
                'cam_fps': round(self.camera.fps, 1),
                'qr': self.camera.processor.last_qr_data,
                'cpu_temp': _cpu_temp(),
            },
            'fan': self.fan.snapshot(),
        }
        if self.body is not None:
            x, y, th = self.body.truth_in_map()
            state['truth'] = {'x': round(x, 3), 'y': round(y, 3), 'th': round(math.degrees(th), 1)}
        return state

    def map_message(self):
        """(header dict, png bytes) for the GUI, or (None, None) when the map is empty."""
        png, meta = self.grid.png()
        if png is None:
            return None, None
        meta['trail'] = self.pose.trail_points()
        return meta, png
