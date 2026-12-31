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

from gymcopter_ext import Dynamics


class NewLander(gym.Env, EzPickle):

    TARGET_RADIUS = 2
    YAW_PENALTY_FACTOR = 50
    XYZ_PENALTY_FACTOR = 25
    DZ_MAX = 10
    DZ_PENALTY = 100

    INSIDE_RADIUS_BONUS = 100

    FRAMES_PER_SECOND = 100

    metadata = {
        'render_modes': ['human', 'rgb_array'],
        'render_fps': FRAMES_PER_SECOND
    }

    def __init__(self, observation_size=10,
                 action_size=4,
                 initial_random_force=30,
                 out_of_bounds_penalty=100,
                 max_steps=1000,
                 max_angle=45,
                 bounds=10,
                 z_init=10):

        EzPickle.__init__(self)
        self.viewer = None
        self.pose = None
        self.action_size = action_size

        self.steps = 0

        self.dynamics = Dynamics(z_init)

        # useful range is -1 .. +1, but spikes can be higher
        self.observation_space = spaces.Box(-np.inf,
                                            +np.inf,
                                            shape=(observation_size,),
                                            dtype=np.float32)

        # Action is two floats [throttle, roll]
        self.action_space = spaces.Box(-1,
                                       +1,
                                       (action_size,),
                                       dtype=np.float32)

        # Pre-convert max-angle degrees to radians
        self.max_angle = np.radians(max_angle)

        # Grab remaining settings
        self.initial_random_force = initial_random_force
        self.out_of_bounds_penalty = out_of_bounds_penalty
        self.max_steps = max_steps
        self.bounds = bounds
        self.z_init = z_init

 
        # For generating CSV file
        self.STATE_NAMES = ['X', 'dX', 'Y', 'dY', 'Z', 'dZ',
                            'Phi', 'dPhi', 'Theta', 'dTheta']

        self.viewer = None

    def reset(self, seed=None, options=None):

        return self.step(np.zeros(self.action_size), initializing=True)[0], {}

    def step(self, action, initializing=False):

        dynamics = self.dynamics

        # Stop motors after safe landing
        if dynamics.z <= 0:
            self.spinning = False

        # In air, set motors from action
        else:
            motors = np.clip(action, 0, 1)    # stay in interval [0,1]
            self.spinning = sum(motors) > 0
            if not initializing:
                dynamics.setMotors(*motors)

        # Assume we're not done yet
        self.done = False

        reward = 0 # self._get_reward(status, state, x, y)

        # Don't run forever!
        if self.steps == self.max_steps:
            self.done = True
        self.steps += 1

        # Extract 2D or 3D components of state and rerturn them with the rest
        return (np.zeros(12, dtype=np.float32),
                reward,
                self.done,
                False,
                {})

    def close(self):

        gym.Env.close(self)
        if self.viewer is not None:
            self.viewer.close()

    def seed(self, seed=None):

        np.random.seed(seed)
        self.np_random, seed = seeding.np_random(seed)
        return [seed]
