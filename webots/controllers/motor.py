'''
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

PROP_SPEED_SCALE = 60

def make_motor(robot, name):
    motor = robot.getDevice(name)
    motor.setPosition(float('inf'))
    return motor

def _start_propeller(robot, name, direction):
    motor = make_motor(robot, name)
    motor.setVelocity(direction * PROP_SPEED_SCALE)

def start_propeller_clockwise(robot, name):
    _start_propeller(robot, name, +1)

def start_propeller_counter_clockwise(robot, name):
    _start_propeller(robot, name, -1)
