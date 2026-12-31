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
from numpy import radians
from time import time
import gymnasium as gym
from gymnasium import spaces
from gymnasium.utils import EzPickle, seeding

from gymcopter_ext import PySimulator


class NewLander(gym.Env, EzPickle):

    FRAMES_PER_SECOND = 100

    Z_INIT_METERS = 10

    metadata = {
        'render_modes': ['human', 'rgb_array'],
        'render_fps': FRAMES_PER_SECOND
    }

    def __init__(self):

        EzPickle.__init__(self)
        self.steps = 0
        self.max_steps = 100

        self._init_sim()

        # Observation space is altitude (m)
        self.observation_space = spaces.Box(0, np.inf, shape=(1,),
                                            dtype=np.float32)

        # Action is throttle
        self.action_space = spaces.Box(-1, +1, (1,), dtype=np.float32)

    def reset(self, seed=None, options=None):

        self.simulator = PySimulator(
                self.FRAMES_PER_SECOND, self.Z_INIT_METERS)

        self._init_sim()

        obs = self.Z_INIT_METERS * np.array((1, ), dtype=np.float32)

        info = {}

        return obs, info

    def step(self, action, initializing=False):

        self.simulator.step(action[0], 0, 0, 0)

        # Assume we're not done yet
        self.done = False

        reward = 0 

        # Don't run forever!
        if self.steps == self.max_steps:
            self.done = True

        self.steps += 1

        obs = self.simulator.z * np.zeros(1, dtype=np.float32)

        return obs, reward, self.done, False,{}
    
    def close(self):

        gym.Env.close(self)

    def _init_sim(self):

        self.simulator = PySimulator(
                self.FRAMES_PER_SECOND, self.Z_INIT_METERS)
