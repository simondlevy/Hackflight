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

from helper import Helper


class InteractiveHelper:

    def __init__(self):

        self.joystick_method_map = {
            'Logitech Gamepad F310': self._getCommandInfoFromGamepad,
            'Microsoft X-Box 360 pad': self._getCommandInfoFromGamepad,
            'NATIONS RADIOMASTER SIM': self._getCommandInfoFromRadio
        }

        self.helper = Helper()

        self.joystick = self.helper.robot.getJoystick()
        self.joystick.enable(self.helper.timestep)

        self.keyboard = self.helper.robot.getKeyboard()
        self.keyboard.enable(self.helper.timestep)

        self.joystick_method = None

        self.helper.robot.step(self.helper.timestep)

        print('>>>>>>>>>>>>>> ', self.joystick.is_connected)

        if self.joystick.is_connected:

            if self.joystick.model in self.joystick_method_map:
                self.joystick_method = (
                        self.joystick_method_map[self.joystick.model])

            else:
                print('Unrecognized joystick %s' % self.joystick.model)

        if self._useKeyboard():
            self._printKeyboardInstructions()

        self.buttons_down = {'hover': False, 'auto': False}

    def startMotorClockwise(self, name):
        self.helper.startMotorClockwise(name)

    def startMotorCounterClockwise(self, name):
        self.helper.startMotorCounterClockwise(name)

    def step(self):

        if self.helper.step() == -1:
            return False

        self.helper.cmdinfo = (self._getCommandInfoFromKeyboard(
           self.keyboard, self.buttons_down, self.helper.cmdinfo)
                   if self._useKeyboard()
                   else self.joystick_method(self.joystick, self.buttons_down,
                                             self.helper.cmdinfo))
        return True

    def makeMotor(self, name):
        return self.helper.makeMotor(name)

    def getYawCommand(self):
        return self.helper.cmdinfo[4]

    def _printKeyboardInstructions(self):
        print('Using keyboard instead:\n')
        print('- Use Enter to take off and land\n')
        print('- Use W and S to go up and down\n')
        print('- Use arrow keys to move horizontally\n')
        print('- Use Q and E to change heading\n')

    def _switchMode(self, what, mode):
        '''A little state-transition machine'''
        return (
            'hovering' if mode == 'armed' and what == 'hover' else
            'armed' if mode == 'hovering' and what == 'hover' else
            'autonomous' if mode == 'hovering' and what == 'auto' else
            'hovering' if mode == 'autonomous' and what == 'auto' else
            mode)

    def checkPressed(self, button, target, what, buttons_down, mode):
        if button == target:
            if not buttons_down[what]:
                mode = self._switchMode(what, mode)
            buttons_down[what] = True
        else:
            buttons_down[what] = False
        return mode

    def _normalizeJoystickAxis(self, rawval):
        return 2 * rawval / (2**16)

    def _readJoystickRaw(self, joystick, index):
        return joystick.getAxisValue(index)

    def _readJoystickAxis(self, joystick, index):
        return self._normalizeJoystickAxis(
                self._readJoystickRaw(joystick, index))

    def _getModeFromButtonOrKeyboard(self, button, hover_button, auto_button,
                                     buttons_down, cmdinfo):

        mode = cmdinfo[0]
        mode = self.checkPressed(button, hover_button, 'hover', buttons_down,
                                 mode)
        return self.checkPressed(button, auto_button, 'auto', buttons_down,
                                 mode)

    def _getCommandInfoFromGamepad(self, joystick, buttons_down, cmdinfo):

        mode = self._getModeFromButtonOrKeyboard(
                joystick.getPressedButton(), 4, 5, buttons_down, cmdinfo)

        thrust = -self._readJoystickAxis(joystick, 1)
        roll = self._readJoystickAxis(joystick, 3)
        pitch = -self._readJoystickAxis(joystick, 4)
        yaw = self._readJoystickAxis(joystick, 0)

        return mode, thrust, roll, pitch, yaw

    def _getCommandInfoFromRadio(self, joystick, buttons_down, cmdinfo):

        button_from_axis = (4 if self._getButtonFromAxis(joystick, 5)
                            else 5 if self._getButtonFromAxis(joystick, 7)
                            else -1)

        mode = self._getModeFromButtonOrKeyboard(
                button_from_axis, 4, 5, buttons_down, cmdinfo)

        thrust = self._readJoystickAxis(joystick, 2)
        roll = self._readJoystickAxis(joystick, 0)
        pitch = self._readJoystickAxis(joystick, 1)
        yaw = self._readJoystickAxis(joystick, 3)

        return mode, thrust, roll, pitch, yaw

    def _getButtonFromAxis(self, joystick, index):

        return self._readJoystickRaw(joystick, index) > 0

    def _getCommandInfoFromKeyboard(self, keyboard, keys_down, cmdinfo):

        key = keyboard.getKey()

        mode = self._getModeFromButtonOrKeyboard(
                key, 4, 32, keys_down, cmdinfo)

        thrust = +1 if key == ord('W') else -1 if key == ord('S') else 0

        roll = (+1 if key == keyboard.RIGHT else
                -1 if key == keyboard.LEFT else
                0)

        pitch = (+1 if key == keyboard.UP else
                 -1 if key == keyboard.DOWN else
                 0)

        yaw = +0.5 if key == ord('E') else -0.5 if key == ord('Q') else 0

        return mode, thrust, roll, pitch, yaw

    def _useKeyboard(self):
        return self.joystick_method is None
