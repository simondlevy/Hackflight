#!/usr/bin/env python3
'''
   3D Copter-Lander class

   Copyright (c) 2026 Simon D. Levy

   This file is part of Hackflight.

   Hackflight is free software: you can redistribute it and/or modify it under
   the terms of the GNU General Public License as published by the Free
   Software Foundation, either version 3 of the License, or (at your option)
   any later version.

   Hackflight is distributed in the hope that it will be useful, but WITHOUT
   ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
   FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
   more details.

   You should have received a copy of the GNU General Public License along with
   Hackflight. If not, see <https://www.gnu.org/licenses/>.
'''

import numpy as np

from gymcopter.envs.newtask import _NewTask


class NewLander(_NewTask):

    TARGET_RADIUS = 2
    YAW_PENALTY_FACTOR = 50
    XYZ_PENALTY_FACTOR = 25
    DZ_MAX = 10
    DZ_PENALTY = 100

    INSIDE_RADIUS_BONUS = 100

    def __init__(self, obs_size=10):

        _NewTask.__init__(self, obs_size, 4)

        # For generating CSV file
        self.STATE_NAMES = ['X', 'dX', 'Y', 'dY', 'Z', 'dZ',
                            'Phi', 'dPhi', 'Theta', 'dTheta']

        self.viewer = None

    def reset(self, seed=None, options=None):

        return _NewTask._reset(self, seed, options)

    def _get_state(self, state):

        keys = ('x', 'dx', 'y', 'dy', 'z', 'dz',
                'phi', 'dphi', 'theta', 'dtheta')

        return [val for val in [state[key] for key in keys]]

    def _get_reward(self, status, state, x, y):

        return 0

        '''
        statepos = np.array([state[v] for v in ('x', 'dx', 'y', 'dy', 'z', 'dz')])
        statepsi = np.array([state[v] for v in ('psi', 'dpsi')])

        # Get penalty based on state and motors
        shaping = -(self.XYZ_PENALTY_FACTOR*np.sqrt(np.sum(statepos**2)) +
                    self.YAW_PENALTY_FACTOR*np.sqrt(np.sum(statepsi**2)))

        if (abs(state['dz']) > self.DZ_MAX):
            shaping -= self.DZ_PENALTY

        reward = ((shaping - self.prev_shaping)
                  if (self.prev_shaping is not None)
                  else 0)

        self.prev_shaping = shaping

        if status == d.STATUS_LANDED:

            self.done = True
            self.spinning = False

            # Win bigly we land safely between the flags
            if np.sqrt(x**2+y**2) < self.TARGET_RADIUS:

                reward += self.INSIDE_RADIUS_BONUS

        return reward
        '''

    def render(self, mode='human'):

        return None if self.viewer is None else self.viewer.render(mode)

    def demo_pose(self, args):

        x, y, z, phi, theta, viewer = args

        while viewer.is_open():

            self._reset(pose=(x, y, z, phi, theta), perturb=False)

            self.render()

            sleep(.01)

        self.close()



    def _get_motors(self, motors):

        return motors
