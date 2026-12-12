"""Odometry increments for the filter, by heading source (see ekf.py): distance from the encoders, heading
change from the IMU ('imu', 'imu+bias') or from the wheels ('wheels', 'wheels+scale').

The wheels' heading change is WHEEL_RADIUS * (right turn - left turn) / track width, counter-clockwise
positive (REP-103). Both encoders count positive forward: NewDODroid's self test drives each motor forward and
requires the encoder's distance to be positive (DODroidSelftest.cpp, singleMotorTest(), else "encoder
reversed"); the odometry and drive controller take their average as the forward speed (DODroidTelemetry.cpp,
DODriveController.cpp: left = vel + rot, right = vel - rot); drive.wheelL_ang / wheelR_ang come from the same
encoders. After a quarter turn the
wheels' turns are compared with the IMU's: if they disagree in sign, an encoder is wired the wrong way round
(the droid's self test reports that too), and a warning says so. The same data give the effective track width
(where the tyres really touch the floor): shown for information, and to pass as --track.
"""

import math

from sources import TRACK_WIDTH, WHEEL_RADIUS


class Increments:
    def __init__(self, heading='imu+bias', track=TRACK_WIDTH):
        self.heading = heading
        self.track = track
        self.sxy = self.sxx = self.turned = 0.0     # sums for the sign check and the track width
        self.checked = False
        self.disagree = False
        self.last_t = None
        self.no_wheels = 0                          # increments without wheel data (lost packet): IMU used

    def wheel_turn(self, dphi):
        """The wheels' heading change (rad, counter-clockwise) with the nominal track width."""
        return WHEEL_RADIUS * (dphi[1] - dphi[0]) / self.track

    def __call__(self, t, data):
        """(ds, dth, dt) for the filter from an 'odom' event."""
        dt = data.get('dt')
        if dt is None or dt <= 0:
            dt = t - self.last_t if self.last_t is not None else 0.05
        self.last_t = t
        dth_imu = data['dth_imu']
        dphi = data.get('dphi')
        if dphi is not None:
            w = self.wheel_turn(dphi)
            self.sxy += dth_imu * w
            self.sxx += w * w
            self.turned += abs(dth_imu)
            if not self.checked and self.turned > math.pi / 2:
                self.checked = True
                self.disagree = self.sxy < 0
                if self.disagree:
                    print('Warning: the wheels turn the other way than the IMU. Is an encoder wired the wrong way '
                          'round? (The droid\'s self test checks it.)')
        if self.heading.startswith('wheels'):
            if dphi is not None:
                return data['ds'], self.wheel_turn(dphi), dt
            self.no_wheels += 1
        return data['ds'], dth_imu, dt

    def effective_track(self):
        """The track width that makes the wheels' turns agree with the IMU's (m), or None before a quarter turn."""
        if self.turned < math.pi / 2 or self.sxy == 0:
            return None
        return self.track * abs(self.sxx / self.sxy)   # IMU turn = k * wheel turn, k = track / effective track
