"""Robot configuration. Edit the values here to match your hardware."""
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent


def project_path(path):
    """Resolve a path from this file relative to the project root."""
    p = Path(path)
    return p if p.is_absolute() else PROJECT_ROOT / p


camera = {
    'resolution': (640, 480),
    'framerate': 30,
    'show_window': False,       # cv2.imshow via X11; keep False when using the web GUI
    # Picamera2 'RGB888' frames are already B,G,R (OpenCV order). Set True if red/blue look swapped.
    'swap_red_blue': False,
    'stream_fps': 20,           # max frames per second sent to the GUI
    'jpeg_quality': 70,
    'overlay_edges': False,     # Canny thumbnail in the top-left corner of the video
    'qr_every_n_frames': 5,     # QR decoding is expensive: run it on one frame out of N
}

server = {
    'host': '0.0.0.0',
    'port': 5000,
    'telemetry_hz': 20,
    'map_min_interval_s': 1.0,  # the map image is re-sent at most this often
}

motor = {
    'left_pins': {'en': 13, 'in_1': 26, 'in_2': 19},
    'right_pins': {'en': 21, 'in_1': 16, 'in_2': 20},
    'pwm_frequency_hz': 1000,
    # Below this duty cycle (%) the tracks do not move: commands are mapped to [min_duty, 100].
    'min_duty': 35,
    # The previous move_left/move_right code drove 'left_pins' forward to turn left, i.e. the
    # pins named 'left' drive the physical right track. swap_sides keeps that tested behaviour.
    # If the robot turns the wrong way, set this to False; if it drives backwards, flip invert_*.
    'swap_sides': True,
    'invert_left': False,
    'invert_right': False,
}

drive = {
    'loop_hz': 50,
    'max_speed_mps': 0.30,       # track speed at 100% command; refined online by the front laser
    'deadman_timeout_s': 0.4,    # motors stop if the GUI stops sending commands
    'slew_per_s': 4.0,           # max change of a track command per second (1.0 = full scale)
    'default_speed_limit': 0.7,
}

safety = {
    'sensor_timeout_s': 1.5,     # motors stop if the sensor loop stalls
    'front_stop_cm': 25,         # forward motion is blocked when an obstacle in the robot's path is
                                 # closer than this to the bumper; turning and reversing stay allowed
    'path_half_width_m': 0.12,   # half the robot width plus a margin: the corridor checked ahead
}

lasers = {
    'channels': {'right': 4, 'front': 5, 'left': 6},   # TCA9548A channel of each VL53L1X
    'distance_mode': 2,          # 1 = short (<=1.3 m, robust to sunlight), 2 = long (<=4 m)
    'timing_budget_ms': 50,      # 50 ms -> 20 Hz per sensor
    # Sensor pose in the robot frame: x forward [m], y left [m], angle [deg, CCW from forward],
    # origin at the robot centre. All three sit on the front bumper like car parking sensors:
    # one in the middle, the other two turned 30 deg outwards. Measure x/y on your robot.
    'mounts': {
        'front': (0.10, 0.00, 0.0),
        'left': (0.10, 0.05, 30.0),
        'right': (0.10, -0.05, -30.0),
    },
    'fov_deg': 15.0,             # effective cone used for mapping (VL53L1X full FoV is 27 deg)
    'min_range_m': 0.04,
    'max_range_m': 3.6,
}

imu = {
    'channel': 3,                # TCA9548A channel of the IMU (MPU-9250 family or ICM-20948)
    'address': 0x68,             # 0x69 if AD0 is tied high
    'rate_hz': 100,
    'accel_range_g': 4,
    'gyro_range_dps': 500,
    # Robot axes (x forward, y left, z up) expressed with sensor axes. Examples:
    #   chip x pointing forward, chip z up        -> ('x', 'y', 'z')
    #   chip y pointing forward, chip z up        -> ('y', '-x', 'z')
    #   chip upside down, chip x forward          -> ('x', '-y', '-z')
    'axis_map': ('x', 'y', 'z'),
    'madgwick_beta': 0.04,
    'mag_tolerance': 0.25,       # magnetometer ignored when |B| deviates more than 25% from calibration
    'mag_only_when_stopped': True,  # motor currents disturb the field: correct the yaw only with motors off
    'calibration_file': 'calibration/imu.json',
}

mapping = {
    'resolution_m': 0.05,
    'size_m': 30.0,
    # 'auto': gyro+magnetometer once the magnetometer is calibrated, gyro only before.
    # 'gyro': ignore the magnetometer (use this if the house has strong magnetic disturbances).
    'heading_source': 'auto',
    'l_occ': 0.85,
    'l_free': -0.4,
    'l_min': -4.0,
    'l_max': 4.0,
    'max_tilt_deg': 8.0,         # skip laser readings when the robot is tilted (beams hit floor/ceiling)
    'scan_rate_dps': 40.0,       # rotation speed during the 360 degree scan
    'maps_dir': 'maps',
    'autosave_s': 30.0,          # map, position and points are kept across restarts (maps/session*)
}

navigation = {
    'cell_m': 0.10,              # planning grid (coarser than the map: faster, and enough for a house)
    'robot_radius_m': 0.15,      # circle that contains the robot while it turns in place
    'clearance_m': 0.35,         # preferred distance from obstacles: closer than this costs more
    'unknown_cost': 3.0,         # extra cost of an unexplored cell (1 = same as a free one)
    'speed': 0.5,                # track command while navigating (also capped by the GUI speed limit)
    'unknown_speed': 0.35,       # ... on unexplored cells
    'lookahead_m': 0.30,
    'goal_tolerance_m': 0.12,
    'replan_s': 2.0,             # the route is recomputed while driving: the map grows
    'blocked_timeout_s': 20.0,   # give up when an obstacle blocks the way for this long
    # warnings shown before starting
    'warn_unknown_m': 0.15,      # route length through unexplored cells
    'warn_narrow_m': 0.08,       # free space left on each side in the narrowest point
    'warn_length_m': 8.0,        # long trips: without encoders the position error grows
    'drift_per_m': 0.04,         # expected position error per metre driven (used in the warning)
}

fan = {
    'gpio': 14,                  # BCM number (physical pin 8): drives the fan's transistor
    'active_high': True,         # GPIO high = fan on (NPN / N-MOSFET on the fan's negative wire)
    'mode': 'auto',              # at start: 'auto' (by CPU temperature), 'on' or 'off'
    'on_c': 60.0,                # auto: on at or above this CPU temperature ...
    'off_c': 50.0,               # ... off again at or below this one
    'interval_s': 2.0,
}

sim = {
    'true_max_speed_mps': 0.24,  # deliberately different from drive.max_speed_mps
    'track_asymmetry': 0.03,     # right track 3% faster than the left one: drift to correct
    'gyro_bias_dps': (0.4, -0.3, 0.6),
    'mag_hard_iron_ut': (14.0, -9.0, 6.0),
    'camera_fps': 15,
}
