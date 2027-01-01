#!/usr/bin/env python3
'''
   Heuristic demo of a landing task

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

def main():

    env = gym.make('gymcopter:Lander-v0')

    env.reset()

    total_reward = 0

    steps = 0

    while True:

        time_sec = steps * env.unwrapped.dt

        throttle = -1 / np.exp(steps)

        obs, reward, done, _, _ = env.step((throttle, ))

        total_reward += reward

        print('t=%3.3fs thr=%f z=%3.3fm dz/dt=%+3.3ffm/s' %
                (time_sec, throttle, obs[0], obs[1]))

        steps += 1

        if done:
            break

    env.close()


main()
