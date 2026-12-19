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

from controller import Robot

import struct


class Helper:

    # These should agree with modes in hackflight/src/datatypes.hpp
    MODES = {'armed': 1, 'hovering': 2, 'autonomous': 3}

    def __init__(self):

        self.robot = Robot()
        self.timestep = int(self.robot.getBasicTimeStep())
        self.emitter = self.robot.getDevice('emitter')

    # Need to take a step to connect to the joystick
    def begin(self):

        self.robot.step(self.timestep)

    def step(self, cmdinfo):

        if self.robot.step(self.timestep) == -1:
            return False

        mode = cmdinfo[0]

        # Send siminfo to fast thread
        self.emitter.send(struct.pack('Iffff', int(self.MODES[mode]),
                          *cmdinfo[1:]))

        return True
