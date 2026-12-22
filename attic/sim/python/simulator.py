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

    def __init__(self, vparams, z_init=0):

        self.vparams = vparams

        self.airborne = False
        self.state = self._mkstate()
        self.dstate = self._mkstate()

        self.state['z'] = z_init
        self.airborne = z_init > 0

    def step(self, motors, dt):

        rpms = [motor * self.vparams['VB'] * self.vparams['KV']
                for motor in motors]

        omega2s = [(rpm * 2 * np.pi / 60)**2 for rpm in rpms]

        u1 = np.sum(self.vparams['B'] * self.RHO * np.array(omega2s))

        ddz = u1 / self.vparams['M'] - self.G 

        s = self.state

        self.airborne = (True if ddz > 0 else
                         False if self.airborne and s['dz'] < 0 and s['z'] <= 0 else
                         self.airborne)

        self._integrate('z', dt)
        self._integrate('dz', dt)

        self.dstate = {'z': self.state['dz'], 'dz': ddz}

        return self. state['z']

    def _mkstate(self):
        return {key: 0 for key in ('z', 'dz')}

    def _integrate(self, what, dt):
        self.state[what] += dt * self.dstate[what] if self.airborne else 0


if __name__ == '__main__':

    apex2_vparams = {

        # Reverse-engineered vehicle constants
        # 'B': 2.4e-8,  # Propeller thrust coefficient
        'B': 3.75e-9,  # Propeller thrust coefficient

        # Actual vehicle constants
        'VB': 7.4,
        'KV': 7000,
        'M': 0.014
    }

    Z_INIT = 1.0

    sim = Simulator(apex2_vparams, Z_INIT)

    DT = 0.032

    k = 0

    while True:

        thr = 0 

        z_sim = sim.step([thr]*4, DT)

        if z_sim <=0:
            break

        print('t=%f z=%f' % (k*DT, z_sim))

        k += 1

    '''
    data = np.loadtxt('../webots/controllers/standard/log.csv',
                      delimiter=",", skiprows=1)

    time_prev = None

    for row in data:

        time_curr = row[0]

        if time_prev is not None:

            dt = time_curr - time_prev

            thr = 0  # float(row[6])

            z = row[12]

            z_sim = sim.step([thr]*4, dt)

            print('time=%4.3f, dt=%0.3f thr=%0.3f z=%0.3f[%0.3f]' %
                  (time_curr, dt, thr, z_sim, z))

        time_prev = time_curr
    '''
