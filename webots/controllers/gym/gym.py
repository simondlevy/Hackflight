#!/usr/bin/env python
'''
   Heuristic demo of a quadcopter landing task using bang-bang control

   Copyright (C) 2027 Simon D. Levy

   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, in version 3.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program. If not, see <http:--www.gnu.org/licenses/>.
'''

from math import cos, sin, acos
import sys
import gymnasium as gym

from controller import Supervisor

import numpy as np

sys.path.append('..')
from quadprops import start_propellers

CRITICAL_HEIGHT_METERS = 3.45
THROTTLE_FULL_PERCENT = 85.75

def euler_to_rotation(phi, theta, psi):
    '''
    https://www.euclideanspace.com/maths/geometry/rotations/conversions/
       eulerToAngle/index.htm
    '''

    c1 = cos(theta/2)
    c2 = cos(psi/2)
    c3 = cos(phi/2)
    s1 = sin(theta/2)
    s2 = sin(psi/2)
    s3 = sin(phi/2)

    return [s1*s2*c3 + c1*c2*s3,
            s1*c2*c3 + c1*s2*s3,
            1 if phi == 0 and theta == 0 and psi == 0 else c1*s2*c3 - s1*c2*s3,
            2 * acos(c1*c2*c3 - s1*s2*s3)]


def main():

    robot = Supervisor()

    start_propellers(robot)

    timestep = robot.getBasicTimeStep()

    robot_node = robot.getFromDef("robot")

    translation_field = robot_node.getField("frame_translation")

    rotation_field = robot_node.getField("frame_rotation")

    env = gym.make('gymcopter:Lander-v0')

    env.reset()

    total_reward = 0

    steps = 0

    # Start with throttle off
    throttle = -1

    while True:

        if robot.step(int(timestep)) == -1:
            break

        time_sec = steps * env.unwrapped.dt

        obs, reward, done, _, _ = env.step((throttle, ))

        z, dz = obs

        throttle = (-1 if z > CRITICAL_HEIGHT_METERS
                    else 2 * THROTTLE_FULL_PERCENT / 100 - 1)

        total_reward += reward

        print('t=%3.3fs   thr=%5.2f%%   z=%6.3fm   dz/dt=%+6.3ffm/s' %
              (time_sec, 100*(throttle+1)/2, z, dz))

        steps += 1

        if done:
            break

        pose = env.unwrapped.pose

        translation_field.setSFVec3f([pose['x'], -pose['y'], pose['z']])

        rotation_field.setSFRotation(
                euler_to_rotation(pose['phi'], pose['theta'], -pose['psi']))


    env.close()

main()
