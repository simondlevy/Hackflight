'''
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

from gym_copter.envs.task import _Task


class Lander(gym.Env):

    def __init__(self):

        gym.Env.__init__(self)

        # Use [-1,+1] for observation space an action space
        self.observation_space = gym.spaces.Box(-1, +1, shape=(1,), dtype=np.float32)
        self.action_space = gym.spaces.Box(-1, +1, (1,), dtype=np.float32)

        self.reset()

    def step(self, action):

        state = np.zeros(1, dtype=np.float32)
        reward = 0
        terminated = False
        truncated = False
        info = {}

        return state, reward, terminated, truncated, info

    def render(self, mode='human'):

        pass

    def reset(self, seed=None, options={}):

        if seed is not None:

            pass  # XXX Seed the random-number generator

        obs = np.zeros(1, dtype=np.float32)

        info = {}

        return obs, info

    def close(self):

        gym.Env.close(self)
