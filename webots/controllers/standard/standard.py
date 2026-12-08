#!/usr/bin/env python
'''
   Python flight simulator main for Hackflight with C++ custom physics plugin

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

import sys

sys.path.append('..')

from interactive_helper import InteractiveHelper
from motors import Motors

def main():

    helper = InteractiveHelper()

    helper.startMotorClockwise('motor_right_rear_cw')
    helper.startMotorCounterClockwise('motor_right_front_ccw')
    helper.startMotorCounterClockwise('motor_left_rear_ccw')
    helper.startMotorClockwise('motor_left_front_cw')

    while True:
        if not helper.step():
            break


main()
