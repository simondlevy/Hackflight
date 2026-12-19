#!/usr/bin/env python
'''
   Hackflight simulator playback

   Copyright (C) 2026 Simon D. Levy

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

from controller import Supervisor

import numpy as np

sys.path.append('..')
from quadprops import start_propellers


def main():

    robot = Supervisor()

    start_propellers(robot)

    timestep = robot.getBasicTimeStep()

    robot_node = robot.getFromDef("robot")

    translation_field = robot_node.getField("frame_translation")

    rotation_field = robot_node.getField("frame_rotation")

    data = np.loadtxt(sys.argv[1], delimiter=",", skiprows=1)

    for vals in data:

        if robot.step(int(timestep)) == -1:
            break

        print('time=%3.2f mode=%s' %
              (vals[0],
               ('idle', 'armed', 'hover', 'auto')[int(vals[1])]))


main()
