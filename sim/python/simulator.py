#!/usr/bin/python3

'''
 Copyright (C) 2026 Simon D. Levy

 This program is free software: you can redistribute it and/or modify
 it under the terms of the GNU General Public License as published by
 the Free Software Foundation, in version 3.

 This program is distributed in the hope that it will be useful,
 but WITHOUT ANY WARRANTY; without even the implied warranty of
 MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 GNU General Public License for more details.

 You should have received a copy of the GNU General Public License
 along with this program. If not, see <http://www.gnu.org/licenses/>.
'''

import numpy as np


class Simulator:

    # Environmental constants
    G = 9.807    # Earth gravity
    RHO = 1.225  # Air density

    def __init__(self, vparams):

        self.vparams = vparams

        self.airborne = False
        self.state = self._mkstate()
        self.dstate = self._mkstate()

    def step(self, thrust_cmd, dt):

        rpm = self._get_thrust_rpm(thrust_cmd)

        omega2 = self._rpm_to_omega_squared(rpm)

        thrust_force = 3 * omega2

        u1 = self.vparams['B'] * self.RHO * thrust_force

        ddz = -self.G + u1 / self.vparams['M']

        s = self.state

        airborne = (True if ddz > 0 else
                    False if self.airborne and s['dz'] < 0 and s['z'] <= 0 else
                    self.airborne)

        self._integrate('z', dt, airborne)
        self._integrate('dz', dt, airborne)

        self.dstate = {'z': self.state['dz'], 'dz': ddz}

        return self.state['z']

    def _mkstate(self):
        return {key: 0 for key in ('z', 'dz')}

    def _get_thrust_rpm(self, motor):
        return motor * self.vparams['VB'] * self.vparams['KV']

    def _rpm_to_omega_squared(self, rpm):
        return rpm * 2 * np.pi / 60

    def _integrate(self, what, dt, airborne):
        self.state[what] += dt * self.dstate[what] if airborne else 0


if __name__ == '__main__':

    apex2_vparams = {

        # Reverse-engineered vehicle constants
        'B': 2.4e-8, # Propeller thrust coefficient

        # Actual vehicle constants
        'VB': 7.4,
        'KV': 7000,         
        'M': 0.014
    }

    sim = Simulator(apex2_vparams)

    data = np.loadtxt('../webots/controllers/standard/log.csv',
            delimiter=",", skiprows=1)

    time_prev = None

    for row in data:

        time_curr = row[0]

        if time_prev is not None:

            dt = time_curr - time_prev

            thr = row[6]

            z = row[12]

            z_sim = sim.step(thr, dt)

            print('time=%4.3f, dt=%0.3f thr=%0.3f z=%0.3f[%0.3f]' %
                  (time_curr, dt, thr, z_sim, z))

        time_prev = time_curr

