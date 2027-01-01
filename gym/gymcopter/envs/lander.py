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
import gymnasium as gym
from gymnasium import spaces
from gymnasium.utils import EzPickle

from gymcopter_ext import PySimulator


class Lander(gym.Env, EzPickle):

    DEFAULT_Z_INIT_METERS = 10

    def __init__(self):

        EzPickle.__init__(self)

        # Observation space is altitude m and its first temporal deriative m/s
        self.observation_space = spaces.Box(
                low=np.array([0, -np.inf], dtype=np.float32),
                high=np.array([self.DEFAULT_Z_INIT_METERS, +np.inf],
                    dtype=np.float32),
                dtype=np.float32)

        self._init_sim()

        # Action is throttle
        self.action_space = spaces.Box(-1, +1, (1,), dtype=np.float32)

        # Store pose for display
        self.pose = {
                key: 0
                for key in ('x', 'y', 'z', 'phi', 'theta', 'psi')
        }

    def reset(self, seed=None, options=None):

        self._init_sim()

        obs = np.array((self.DEFAULT_Z_INIT_METERS, 0), dtype=np.float32)

        info = {}

        return obs, info

    def step(self, action, initializing=False):

        sim = self.simulator

        sim.step(action[0], 0, 0, 0)

        reward = 0

        obs = np.array((sim.z, sim.dz), dtype=np.float32)

        done = obs[0] <= 0

        pose = sim.x, sim.y, sim.z, sim.phi, sim.theta, sim.psi

        self.pose = {key: val for key, val in zip(self.pose.keys(), pose)}

        return obs, reward, done, False, {}

    def close(self):

        gym.Env.close(self)

    def _init_sim(self):

        self.simulator = PySimulator(
                0, 0, self.observation_space.high[0], 0, 0, 0)
        
        self.dt = self.simulator.dt
