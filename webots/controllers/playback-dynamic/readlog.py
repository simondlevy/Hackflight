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

from comms import Comms


class LogReader:

    # Should agree with modes in datatypes.hpp
    MODE_ARMED = 1
    MODE_HOVER = 2
    MODE_AUTO = 3

    def __init__(self):


        self.comms = Comms()

        self.robot = self.comms.robot

        self.keyboard = self.robot.getKeyboard()
        self.keyboard.enable(self.comms.timestep)

        self.comms.begin()

        self.buttons_down = {'hover': False, 'auto': False}

        self.cmdinfo = self.MODE_ARMED, 0, 0, 0, 0

    def startMotorClockwise(self, name):
        self.comms.startMotorClockwise(name)

    def startMotorCounterClockwise(self, name):
        self.comms.startMotorCounterClockwise(name)

    def step(self, cmdinfo):

        self.cmdinfo = cmdinfo

        if self.comms.step(self.cmdinfo) == -1:
            return False

        return True
