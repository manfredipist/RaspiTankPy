"""Madgwick orientation filter (gyroscope + accelerometer [+ magnetometer]).

Port of S. Madgwick's reference implementation. The quaternion q rotates body-frame vectors
into the earth frame (x = magnetic north, y = west, z = up). Body frame: x forward, y left,
z up. Euler angles returned by euler(): roll + = right side down, pitch + = nose up,
yaw + = counter-clockwise seen from above (radians).
"""
import math


def quat_from_accel_mag(accel, mag=None):
    """Orientation from one gravity (+ field) measurement (TRIAD). yaw = 0 without mag."""
    ax, ay, az = accel
    n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
    up = (ax / n, ay / n, az / n)
    ref = mag if mag is not None else (1.0, 0.0, 0.0)
    # west = up x field ; north = west x up  (all expressed in body coordinates)
    wx = up[1] * ref[2] - up[2] * ref[1]
    wy = up[2] * ref[0] - up[0] * ref[2]
    wz = up[0] * ref[1] - up[1] * ref[0]
    wn = math.sqrt(wx * wx + wy * wy + wz * wz)
    if wn < 1e-9:
        return (1.0, 0.0, 0.0, 0.0)
    west = (wx / wn, wy / wn, wz / wn)
    north = (west[1] * up[2] - west[2] * up[1],
             west[2] * up[0] - west[0] * up[2],
             west[0] * up[1] - west[1] * up[0])
    # Rows of R (body -> earth) are the earth axes expressed in body coordinates.
    r = (north, west, up)
    return _quat_from_matrix(r)


def _quat_from_matrix(r):
    m00, m01, m02 = r[0]
    m10, m11, m12 = r[1]
    m20, m21, m22 = r[2]
    tr = m00 + m11 + m22
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = (0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s)
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2
        q = ((m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s)
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2
        q = ((m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s)
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2
        q = ((m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s)
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


class Madgwick:
    def __init__(self, beta=0.04):
        self.beta = beta
        self.q = (1.0, 0.0, 0.0, 0.0)

    def reset(self, q=(1.0, 0.0, 0.0, 0.0)):
        self.q = q

    def update_imu(self, gyro, accel, dt):
        q0, q1, q2, q3 = self.q
        gx, gy, gz = gyro
        ax, ay, az = accel
        qd0 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz)
        qd1 = 0.5 * (q0 * gx + q2 * gz - q3 * gy)
        qd2 = 0.5 * (q0 * gy - q1 * gz + q3 * gx)
        qd3 = 0.5 * (q0 * gz + q1 * gy - q2 * gx)

        an = math.sqrt(ax * ax + ay * ay + az * az)
        if an > 1e-9:
            ax /= an
            ay /= an
            az /= an
            _2q0, _2q1, _2q2, _2q3 = 2 * q0, 2 * q1, 2 * q2, 2 * q3
            _4q0, _4q1, _4q2 = 4 * q0, 4 * q1, 4 * q2
            _8q1, _8q2 = 8 * q1, 8 * q2
            q0q0, q1q1, q2q2, q3q3 = q0 * q0, q1 * q1, q2 * q2, q3 * q3
            s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay
            s1 = (_4q1 * q3q3 - _2q3 * ax + 4 * q0q0 * q1 - _2q0 * ay - _4q1
                  + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az)
            s2 = (4 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2
                  + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az)
            s3 = 4 * q1q1 * q3 - _2q1 * ax + 4 * q2q2 * q3 - _2q2 * ay
            sn = math.sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3)
            if sn > 1e-12:
                qd0 -= self.beta * s0 / sn
                qd1 -= self.beta * s1 / sn
                qd2 -= self.beta * s2 / sn
                qd3 -= self.beta * s3 / sn
        self._integrate(qd0, qd1, qd2, qd3, dt)

    def update(self, gyro, accel, mag, dt):
        mx, my, mz = mag
        mn = math.sqrt(mx * mx + my * my + mz * mz)
        if mn < 1e-9:
            self.update_imu(gyro, accel, dt)
            return
        q0, q1, q2, q3 = self.q
        gx, gy, gz = gyro
        ax, ay, az = accel
        qd0 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz)
        qd1 = 0.5 * (q0 * gx + q2 * gz - q3 * gy)
        qd2 = 0.5 * (q0 * gy - q1 * gz + q3 * gx)
        qd3 = 0.5 * (q0 * gz + q1 * gy - q2 * gx)

        an = math.sqrt(ax * ax + ay * ay + az * az)
        if an > 1e-9:
            ax /= an
            ay /= an
            az /= an
            mx /= mn
            my /= mn
            mz /= mn
            _2q0mx = 2 * q0 * mx
            _2q0my = 2 * q0 * my
            _2q0mz = 2 * q0 * mz
            _2q1mx = 2 * q1 * mx
            _2q0, _2q1, _2q2, _2q3 = 2 * q0, 2 * q1, 2 * q2, 2 * q3
            _2q0q2 = 2 * q0 * q2
            _2q2q3 = 2 * q2 * q3
            q0q0, q0q1, q0q2, q0q3 = q0 * q0, q0 * q1, q0 * q2, q0 * q3
            q1q1, q1q2, q1q3 = q1 * q1, q1 * q2, q1 * q3
            q2q2, q2q3, q3q3 = q2 * q2, q2 * q3, q3 * q3

            # Reference direction of the earth's magnetic field
            hx = (mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2
                  + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3)
            hy = (_2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1
                  + my * q2q2 + _2q2 * mz * q3 - my * q3q3)
            _2bx = math.sqrt(hx * hx + hy * hy)
            _2bz = (-_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1
                    + _2q2 * my * q3 - mz * q2q2 + mz * q3q3)
            _4bx = 2 * _2bx
            _4bz = 2 * _2bz

            e1 = 2 * q1q3 - _2q0q2 - ax
            e2 = 2 * q0q1 + _2q2q3 - ay
            e3 = 1 - 2 * q1q1 - 2 * q2q2 - az
            e4 = _2bx * (0.5 - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx
            e5 = _2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my
            e6 = _2bx * (q0q2 + q1q3) + _2bz * (0.5 - q1q1 - q2q2) - mz

            s0 = (-_2q2 * e1 + _2q1 * e2 - _2bz * q2 * e4
                  + (-_2bx * q3 + _2bz * q1) * e5 + _2bx * q2 * e6)
            s1 = (_2q3 * e1 + _2q0 * e2 - 4 * q1 * e3 + _2bz * q3 * e4
                  + (_2bx * q2 + _2bz * q0) * e5 + (_2bx * q3 - _4bz * q1) * e6)
            s2 = (-_2q0 * e1 + _2q3 * e2 - 4 * q2 * e3 + (-_4bx * q2 - _2bz * q0) * e4
                  + (_2bx * q1 + _2bz * q3) * e5 + (_2bx * q0 - _4bz * q2) * e6)
            s3 = (_2q1 * e1 + _2q2 * e2 + (-_4bx * q3 + _2bz * q1) * e4
                  + (-_2bx * q0 + _2bz * q2) * e5 + _2bx * q1 * e6)
            sn = math.sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3)
            if sn > 1e-12:
                qd0 -= self.beta * s0 / sn
                qd1 -= self.beta * s1 / sn
                qd2 -= self.beta * s2 / sn
                qd3 -= self.beta * s3 / sn
        self._integrate(qd0, qd1, qd2, qd3, dt)

    def _integrate(self, qd0, qd1, qd2, qd3, dt):
        q0, q1, q2, q3 = self.q
        q0 += qd0 * dt
        q1 += qd1 * dt
        q2 += qd2 * dt
        q3 += qd3 * dt
        n = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
        self.q = (q0 / n, q1 / n, q2 / n, q3 / n)

    def euler(self):
        """(roll, pitch, yaw) in radians; see module docstring for the sign conventions."""
        q0, q1, q2, q3 = self.q
        roll = math.atan2(q0 * q1 + q2 * q3, 0.5 - q1 * q1 - q2 * q2)
        pitch = -math.asin(max(-1.0, min(1.0, -2.0 * (q1 * q3 - q0 * q2))))
        yaw = math.atan2(q1 * q2 + q0 * q3, 0.5 - q2 * q2 - q3 * q3)
        return roll, pitch, yaw
