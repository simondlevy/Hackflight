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

    def step(self):

        self.cmdinfo = (self._getCommandInfoFromKeyboard(
           self.keyboard, self.buttons_down))

        if self.comms.step(self.cmdinfo) == -1:
            return False

        return True

    def getYawCommand(self):
        return self.cmdinfo[4]

    def _printKeyboardInstructions(self):
        print('Using keyboard instead:\n')
        print('- Use Enter to take off and land\n')
        print('- Use W and S to go up and down\n')
        print('- Use arrow keys to move horizontally\n')
        print('- Use Q and E to change heading\n')

    def _switchMode(self, what, mode):
        '''A little state-transition machine'''
        return (
            self.MODE_HOVER if mode == self.MODE_ARMED and what == 'hover' else
            self.MODE_ARMED if mode == self.MODE_HOVER and what == 'hover' else
            self.MODE_AUTO if mode == self.MODE_HOVER and what == 'auto' else
            self.MODE_HOVER if mode == self.MODE_AUTO and what == 'auto' else
            mode)

    def checkPressed(self, button, target, what, buttons_down, mode):
        if button == target:
            if not buttons_down[what]:
                mode = self._switchMode(what, mode)
            buttons_down[what] = True
        else:
            buttons_down[what] = False
        return mode

    def _getModeFromButtonOrKeyboard(self, button, hover_button, auto_button,
                                     buttons_down):

        mode = self.cmdinfo[0]
        mode = self.checkPressed(button, hover_button, 'hover', buttons_down,
                                 mode)
        return self.checkPressed(button, auto_button, 'auto', buttons_down,
                                 mode)

        return mode, thrust, roll, pitch, yaw

    def _getCommandInfoFromKeyboard(self, keyboard, keys_down):

        key = keyboard.getKey()

        mode = self._getModeFromButtonOrKeyboard(key, 4, 32, keys_down)

        thrust = +1 if key == ord('W') else -1 if key == ord('S') else 0

        roll = (+1 if key == keyboard.RIGHT else
                -1 if key == keyboard.LEFT else
                0)

        pitch = (+1 if key == keyboard.UP else
                 -1 if key == keyboard.DOWN else
                 0)

        yaw = +0.5 if key == ord('E') else -0.5 if key == ord('Q') else 0

        return mode, thrust, roll, pitch, yaw
