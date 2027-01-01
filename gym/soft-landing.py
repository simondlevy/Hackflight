#!/usr/bin/env python3
'''
   Heuristic demo of a quadcopter gentle landing

   Copyright (c) 2027 Simon D. Levy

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

THROTTLE_PERCENT = 49.875

def main():

    env = gym.make('gymcopter:Lander-v0')

    env.reset()

    total_reward = 0

    steps = 0

    while True:

        time_sec = steps * env.unwrapped.dt

        throttle = 2 * THROTTLE_PERCENT / 100 - 1

        obs, reward, done, _, _ = env.step((throttle, ))

        z, dz = obs

        total_reward += reward

        print('t=%3.3fs   thr=%5.2f%%   z=%6.3fm   dz/dt=%+6.3fm/s' %
              (time_sec, THROTTLE_PERCENT, z, dz))

        steps += 1

        if done:
            break

    env.close()


main()
