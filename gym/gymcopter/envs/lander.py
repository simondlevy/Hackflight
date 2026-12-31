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

import abc

import numpy as np
from numpy import radians
from time import time

import gymnasium as gym
from gymnasium import spaces
from gymnasium.utils import EzPickle, seeding

from gymcopter.dynamics import Dynamics
from gymcopter.vehicles.dji_phantom import vehicle_params

class _Task(gym.Env, EzPickle):

    FRAMES_PER_SECOND = 100

    metadata = {
        'render_modes': ['human', 'rgb_array'],
        'render_fps': FRAMES_PER_SECOND
    }

    def __init__(self, observation_size, action_size,
                 initial_random_force=30,
                 out_of_bounds_penalty=100,
                 max_steps=1000,
                 max_angle=45,
                 bounds=10,
                 initial_altitude=10):

        EzPickle.__init__(self)
        self.viewer = None
        self.pose = None
        self.action_size = action_size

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
        self.initial_altitude = initial_altitude

    def set_altitude(self, altitude):

        self.initial_altitude = altitude

    def seed(self, seed=None):

        np.random.seed(seed)
        self.np_random, seed = seeding.np_random(seed)
        return [seed]

    def _reset(self, seed=None, options=None, pose=None, perturb=True):

        self.unwrapped.seed = seed

        if pose is None:
            pose = (0, 0, self.initial_altitude, 0, 0)

        # Support for rendering
        self.pose = None
        self.spinning = False
        self.done = False

        # Support for reward shaping
        self.prev_shaping = None

        # Create dynamics model
        self.dynamics = Dynamics(vehicle_params, self.FRAMES_PER_SECOND)

        # Set up initial conditions
        state = np.zeros(12)
        d = self.dynamics
        state[d.STATE_X] = pose[0]
        state[d.STATE_Y] = pose[1]
        state[d.STATE_Z] = -pose[2]  # NED
        state[d.STATE_PHI] = radians(pose[3])
        state[d.STATE_THETA] = radians(pose[4])
        self.dynamics.setState(state)

        # We'll use X-axis perturbation for flag direction in 2D renderer
        self.initial_random_x = 0

        # Perturb with a random force
        if perturb:

            perturbation = (self._randforce(),  # X
                            self._randforce(),  # Y
                            self._randforce(),  # Z
                            0,                  # phi
                            0,                  # theta
                            0)                  # psi

            self.dynamics.perturb(np.array(perturbation))

            self.initial_random_x = np.sign(perturbation[1])

        # No steps or reward yet
        self.steps = 0

        # Helps synchronize rendering to dynamics
        self.start = time()

        # Return initial state along with empty dictionary
        return self.step(np.zeros(self.action_size), initializing=True)[0], {}

    def _randforce(self):

        return np.random.uniform(-self.initial_random_force,
                                 + self.initial_random_force)

    @abc.abstractmethod
    def _get_reward(self, status, state, dynamics, x, y):
        return 0

##############################################################################

class Lander(_Task):

    TARGET_RADIUS = 2
    YAW_PENALTY_FACTOR = 50
    XYZ_PENALTY_FACTOR = 25
    DZ_MAX = 10
    DZ_PENALTY = 100

    INSIDE_RADIUS_BONUS = 100

    def __init__(self, obs_size=10):

        _Task.__init__(self, obs_size, 4)

        # For generating CSV file
        self.STATE_NAMES = ['X', 'dX', 'Y', 'dY', 'Z', 'dZ',
                            'Phi', 'dPhi', 'Theta', 'dTheta']

        self.viewer = None

    def reset(self, seed=None, options=None):

        return _Task._reset(self, seed, options)

    def step(self, action, initializing=False):

        # Abbreviation
        dynamics = self.dynamics
        status = dynamics.getStatus()

        motors = np.zeros(4)

        # Stop motors after safe landing
        if status == dynamics.STATUS_LANDED:
            self.spinning = False

        # In air, set motors from action
        else:
            motors = np.clip(action, 0, 1)    # stay in interval [0,1]
            self.spinning = sum(motors) > 0
            if not initializing:
                dynamics.setMotors(self._get_motors(motors))

        # Get new state from dynamics
        state = dynamics.getState()

        x, y = state['x'], state['y']

        # Set pose for display
        self.pose = (x, y, state['z'],
                     state['phi'], state['theta'], state['psi'])

        # Assume we're not done yet
        self.done = False

        reward = self._get_reward(status, state, dynamics, x, y)

        # Lose bigly if we go outside window
        if abs(x) >= self.bounds or abs(y) >= self.bounds:
            self.done = True
            reward -= self.out_of_bounds_penalty

        # Lose bigly for excess roll or pitch
        elif (abs(state['phi']) >= self.max_angle or
              abs(state['theta']) >= self.max_angle):
            self.done = True
            reward = -self.out_of_bounds_penalty

        # It's all over if we crash
        elif status == dynamics.STATUS_CRASHED:

            # Crashed!
            self.done = True
            self.spinning = False

        # Don't run forever!
        if self.steps == self.max_steps:
            self.done = True
        self.steps += 1

        # Extract 2D or 3D components of state and rerturn them with the rest
        return (np.array(self._get_state(state), dtype=np.float32),
                reward,
                self.done,
                False,
                {})

    def close(self):

        gym.Env.close(self)
        if self.viewer is not None:
            self.viewer.close()

    ##########################################################################

    def _get_state(self, state):

        keys = ('x', 'dx', 'y', 'dy', 'z', 'dz',
                'phi', 'dphi', 'theta', 'dtheta')

        return [val for val in [state[key] for key in keys]]

    def _get_reward(self, status, state, d, x, y):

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
