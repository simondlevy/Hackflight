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


class UI:

    TAKEOFF_BUTTON = 4  # left button
    POS_HOLD_BUTTON = 5  # right button
    AUTOPILOT_BUTTON = 0  # 'A' button

    TAKEOFF_KEY = 4  # Enter
    POS_HOLD_KEY = 32  # spacebar
    AUTOPILOT_KEY = 65  # 'a'

    WIND_NORTH_KEY = 56  # numeric keypad 8
    WIND_SOUTH_KEY = 50  # numeric keypad 2
    WIND_EAST_KEY = 54  # numeric keypad 6
    WIND_WEST_KEY = 52  # numeric keypad 4
    WIND_RESET_KEY = 53  # numeric keypad 5

    # Should agree with modes in datatypes.hpp
    MODE_ARMED = 1
    MODE_HOVER = 2
    MODE_AUTO = 3

    # Should agree with levels in pidcontrol.hpp
    PID_ALT_HOLD = 1
    PID_POS_HOLD = 2

    #  Wind-speed GUI
    MAX_WIND_SPEED_KPH = 20

    # Graphics attributes for display
    DISPLAY_BG_COLOR = 0x1E1E1E
    DISPLAY_BG_ALPHA = 0.85  # 0.0 (transparent) to 1.0 (opaque)
    DISPLAY_CROSSHAIR_LEN = 110
    DISPLAY_LEFT_STICK_X = 120
    DISPLAY_RIGHT_STICK_X = 400
    DISPLAY_STICK_LABEL_FONT_SIZE = 25
    DISPLAY_CONTROL_LEVEL_X = 620
    DISPLAY_ALT_HOLD_Y = 75
    DISPLAY_POS_HOLD_Y = 200
    DISPLAY_CONTROL_LEVEL_FONT_SIZE = 30
    DISPLAY_CONTROL_LEVEL_FONT_SIZE = 30
    DISPLAY_CONTROL_LEVEL_COLOR_ON = 0xFF0000
    DISPLAY_CONTROL_LEVEL_COLOR_OFF = 0x555555
    DISPLAY_CROSSHAIR_THICKNESS = 3
    DISPLAY_CROSSHAIR_COLOR = 0x888888
    DISPLAY_STICK_LABEL_COLOR = 0xFFFFFF
    DISPLAY_LEFT_STICK_COLOR = 0x00EEFF
    DISPLAY_RIGHT_STICK_COLOR = 0xFFAB00
    DISPLAY_CROSSHAIR_DOT_RADIUS = 10
    DISPLAY_BORDER_COLOR = 0x00FFFF
    DISPLAY_FIRST_SEPARATOR_X = 550
    DISPLAY_SECOND_SEPARATOR_X = 900
    DISPLAY_WIND_X = 1100
    DISPLAY_WIND_COLOR = 0x00FF00
    DISPLAY_CROSSHAIR_LABEL_X_PIX_PER_CHAR = 8
    DISPLAY_CROSSHAIR_LABEL_Y_OFFSET = 30
    DISPLAY_WIND_SPEED_MAX_KPH = 30
    DISPLAY_WIND_SPEED_FONT_SIZE = 20

    def __init__(self):

        self.joystick_method_map = {
            'Logitech Gamepad F310': self._getCommandInfoFromGamepad,
            'Microsoft X-Box 360 pad': self._getCommandInfoFromGamepad,
            'NATIONS RADIOMASTER SIM': self._getCommandInfoFromRadio
        }

        self.comms = Comms()

        self.robot = self.comms.robot

        self.display = self.robot.getDevice('display')

        self.joystick = self.robot.getJoystick()
        self.joystick.enable(self.comms.timestep)

        self.keyboard = self.robot.getKeyboard()
        self.keyboard.enable(self.comms.timestep)

        self.joystick_method = None

        self.comms.begin()

        if self.joystick.is_connected:

            if self.joystick.model in self.joystick_method_map:
                self.joystick_method = (
                        self.joystick_method_map[self.joystick.model])

            else:
                print('Unrecognized joystick %s' % self.joystick.model)

        if self._useKeyboard():
            self._printKeyboardInstructions()

        self.buttons_down = {
            key: False for key in ('takeoff', 'pos_hold', 'autopilot')
        }

        self.message = (
                self.MODE_ARMED,
                self.PID_POS_HOLD,
                0, 0, 0, 0,       # setpoint
                0, 0)             # wind speed

        self._wind_speed = [0., 0.]

    def startMotorClockwise(self, name):
        self.comms.startMotorClockwise(name)

    def startMotorCounterClockwise(self, name):
        self.comms.startMotorCounterClockwise(name)

    def step(self):

        cmd = (
                self._getCommandInfoFromKeyboard(
                    self.keyboard, self.buttons_down)
                if self._useKeyboard()
                else self.joystick_method(
                    self.joystick, self.buttons_down))

        windn, winde, windr = cmd[3]

        newwindn = self._addWind(6, windn, windr)
        newwinde = self._addWind(7, winde, windr)

        self.message = (cmd[0], cmd[1], *cmd[2], newwindn, newwinde)

        self._showDisplay(self.display, cmd[1], cmd[2], (newwindn, newwinde))

        return self.comms.step(self.message) != -1

    def getYawCommand(self):
        return self.message[4]

    # ------------------------------------------------------------------------

    def _showDisplay(self, display, control_level, sticks, wind_speed):

        # Clear background
        width = self.display.getWidth()
        height = self.display.getHeight()
        display.setColor(self.DISPLAY_BG_COLOR)
        display.setAlpha(self.DISPLAY_BG_ALPHA)
        display.fillRectangle(0, 0, width, height)

        # Reset alpha to fully opaque for foreground elements
        display.setAlpha(1.0)

        self._showStick(display, width, height, sticks[3], sticks[0],
                        self.DISPLAY_LEFT_STICK_X, 'THR/YAW',
                        self.DISPLAY_LEFT_STICK_COLOR)

        self._showStick(display, width, height, sticks[1], sticks[2],
                        self.DISPLAY_RIGHT_STICK_X, 'PIT/ROL',
                        self.DISPLAY_RIGHT_STICK_COLOR)

        self._drawVerticalSeparator(
                display, height, self.DISPLAY_FIRST_SEPARATOR_X)

        self._showControlLevel(display, 'ALT-HOLD', self.DISPLAY_ALT_HOLD_Y,
                               True)

        self._showControlLevel(display, 'POS-HOLD', self.DISPLAY_POS_HOLD_Y,
                               control_level == self.PID_POS_HOLD)

        self._drawVerticalSeparator(
                display, height, self.DISPLAY_SECOND_SEPARATOR_X)

        ws_e = wind_speed[1]
        ws_n = wind_speed[0]

        self._showCrosshair(display, width, height,
                            self._normalizeWindSpeed(ws_e),
                            self._normalizeWindSpeed(ws_n),
                            self.DISPLAY_WIND_X,
                            ('WIND kph: ' +
                             self._windSignToName(ws_n, 'NS') + ',' +
                             self._windSignToName(ws_e, 'EW')),
                            self.DISPLAY_WIND_COLOR,
                            self.DISPLAY_WIND_COLOR)

        '''
        self._drawText(display, '(N=%d,E=%d)' % (ws_n, ws_e),
                ws_dot_x+self.DISPLAY_CROSSHAIR_DOT_RADIUS,
                ws_dot_y-3*self.DISPLAY_CROSSHAIR_DOT_RADIUS,
                self.DISPLAY_WIND_COLOR,
                self.DISPLAY_WIND_SPEED_FONT_SIZE)
        '''

    def _windSignToName(self, val, names):
        return ('%2d %s' % (abs(val), names[0] if val < 0 else names[1]))

    def _normalizeWindSpeed(self, ws):
        return ws / self.DISPLAY_WIND_SPEED_MAX_KPH

    def _drawVerticalSeparator(self, display, height, x):

        display.setColor(self.DISPLAY_BORDER_COLOR)
        display.drawLine(x, 0, x, height)

    def _showControlLevel(self, display, name, pos_y, is_on):

        self._drawText(display, name, self.DISPLAY_CONTROL_LEVEL_X, pos_y,
                       (self.DISPLAY_CONTROL_LEVEL_COLOR_ON if is_on else
                        self.DISPLAY_CONTROL_LEVEL_COLOR_OFF),
                       self.DISPLAY_CONTROL_LEVEL_FONT_SIZE)

    def _showStick(self, display, width, height, value_x, value_y,
                   ctrx, label, indicator_color):

        self._showCrosshair(display, width, height, value_x, value_y,
                            ctrx, label, self.DISPLAY_STICK_LABEL_COLOR,
                            indicator_color)

    def _showCrosshair(self, display, width, height, value_x, value_y,
                       ctrx, label, font_color, indicator_color):

        self._drawText(display, label,
                       (ctrx-len(label) *
                        self.DISPLAY_CROSSHAIR_LABEL_X_PIX_PER_CHAR),
                       height-self.DISPLAY_CROSSHAIR_LABEL_Y_OFFSET,
                       font_color, self.DISPLAY_STICK_LABEL_FONT_SIZE)

        display.setColor(self.DISPLAY_CROSSHAIR_COLOR)
        h2 = height / 2
        half = self.DISPLAY_CROSSHAIR_THICKNESS // 2

        x1 = ctrx - self.DISPLAY_CROSSHAIR_LEN
        x2 = ctrx + self.DISPLAY_CROSSHAIR_LEN
        display.fillRectangle(x1, h2 - half, abs(x2 - x1) + 1,
                              self.DISPLAY_CROSSHAIR_THICKNESS)

        y1 = h2 - self.DISPLAY_CROSSHAIR_LEN
        y2 = h2 + self.DISPLAY_CROSSHAIR_LEN
        display.fillRectangle(ctrx - half, y1,
                              self.DISPLAY_CROSSHAIR_THICKNESS,
                              abs(y2 - y1) + 1)

        display.setColor(indicator_color)
        display.fillOval(ctrx + self.DISPLAY_CROSSHAIR_LEN * value_x,
                         height/2 - self.DISPLAY_CROSSHAIR_LEN * value_y,
                         self.DISPLAY_CROSSHAIR_DOT_RADIUS,
                         self.DISPLAY_CROSSHAIR_DOT_RADIUS)

    def _drawText(self, display, text, x, y, color, size):

        display.setFont('Arial', size, True)
        display.setColor(color)
        display.drawText(text, x, y)

    def _addWind(self, index, incval, reset):
        return 0 if reset else self.message[index] + incval

    def _printKeyboardInstructions(self):
        print('Using keyboard instead:\n')
        print('- Use Enter to take off and land\n')
        print('- Use W and S to go up and down\n')
        print('- Use arrow keys to move horizontally\n')
        print('- Use Q and E to change heading\n')

    def _switchMode(self, mode, what):
        '''A little state-transition machine'''

        return (

                self.MODE_HOVER if (mode == self.MODE_ARMED
                                    and what == 'takeoff') else

                self.MODE_ARMED if (mode == self.MODE_HOVER
                                    and what == 'takeoff') else

                self.MODE_AUTO if (mode == self.MODE_HOVER
                                   and what == 'autopilot') else

                self.MODE_HOVER if (mode == self.MODE_AUTO
                                    and what == 'autopilot') else

                mode)

    def _switchPidControl(self, level, _):
        '''Another little state-transition machine'''

        return (

                self.PID_POS_HOLD if level == self.PID_ALT_HOLD else

                self.PID_ALT_HOLD if level == self.PID_POS_HOLD else

                level)

    def _checkPressedMode(self, button, target, what, buttons_down, mode):

        return self._checkPressed(button, target, what, buttons_down, mode,
                                  self._switchMode)

    def _checkPressed(self, button, target, what, buttons_down, value,
                      switchfun):

        if button == target:
            if not buttons_down[what]:
                value = switchfun(value, what)
            buttons_down[what] = True
        else:
            buttons_down[what] = False

        return value

    def _normalizeJoystickAxis(self, rawval):
        return 2 * rawval / (2**16)

    def _readJoystickRaw(self, joystick, index):
        return joystick.getAxisValue(index)

    def _readJoystickAxis(self, joystick, index):
        return self._normalizeJoystickAxis(
                self._readJoystickRaw(joystick, index))

    def _getSettingsFromButtonOrKeyboard(self, button, takeoff_button,
                                         autopilot_button, pos_hold_button,
                                         buttons_down):

        mode = self.message[0]
        mode = self._checkPressedMode(button, takeoff_button, 'takeoff',
                                      buttons_down, mode)
        mode = self._checkPressedMode(button, autopilot_button, 'autopilot',
                                      buttons_down, mode)

        pid_level = self.message[1]
        pid_level = (
                self._checkPressed(button, pos_hold_button, 'pos_hold',
                                   buttons_down, pid_level,
                                   self._switchPidControl))

        return mode, pid_level

    def _getCommandInfoFromGamepad(self, joystick, buttons_down):

        mode, pid_level = self._getSettingsFromButtonOrKeyboard(
                joystick.getPressedButton(), self.TAKEOFF_BUTTON,
                self.AUTOPILOT_BUTTON, self.POS_HOLD_BUTTON, buttons_down)

        thrust = -self._readJoystickAxis(joystick, 1)
        roll = self._readJoystickAxis(joystick, 3)
        pitch = -self._readJoystickAxis(joystick, 4)
        yaw = self._readJoystickAxis(joystick, 0)

        return mode, pid_level, (thrust, roll, pitch, yaw), (0, 0, 0)

    def _getCommandInfoFromRadio(self, joystick, buttons_down):

        button_from_axis = (self.TAKEOFF_BUTTON
                            if self._getButtonFromAxis(joystick, 5)
                            else self.AUTOPILOT_BUTTON
                            if self._getButtonFromAxis(joystick, 7)
                            else -1)

        mode, pid_level = self._getSettingsFromButtonOrKeyboard(
                button_from_axis, self.TAKEOFF_BUTTON, self.AUTOPILOT_BUTTON,
                self.POS_HOLD_KEY, buttons_down)

        thrust = self._readJoystickAxis(joystick, 2)
        roll = self._readJoystickAxis(joystick, 0)
        pitch = self._readJoystickAxis(joystick, 1)
        yaw = self._readJoystickAxis(joystick, 3)

        return mode, pid_level, (thrust, roll, pitch, yaw), (0, 0, 0)

    def _getButtonFromAxis(self, joystick, index):

        return self._readJoystickRaw(joystick, index) > 0

    def _getCommandInfoFromKeyboard(self, keyboard, keys_down):

        key = keyboard.getKey()

        mode, pid_level = self._getSettingsFromButtonOrKeyboard(
                key, self.TAKEOFF_KEY, self.AUTOPILOT_KEY,
                self.POS_HOLD_KEY, keys_down)

        thr = self._keyToDirection(key, ord('W'), ord('S'))
        rol = self._keyToDirection(key, keyboard.RIGHT, keyboard.LEFT)
        pit = self._keyToDirection(key, keyboard.UP, keyboard.DOWN)
        yaw = self._keyToDirection(key, ord('E'), ord('Q')) * 0.5

        winde = self._keyToDirection(
                key, self.WIND_EAST_KEY, self.WIND_WEST_KEY)

        windn = self._keyToDirection(
                key, self.WIND_NORTH_KEY, self.WIND_SOUTH_KEY)

        windr = key == self.WIND_RESET_KEY

        return mode, pid_level, (thr, rol, pit, yaw), (windn, winde, windr)

    def _keyToDirection(self, key, more, less):
        return +1 if key == more else -1 if key == less else 0

    def _useKeyboard(self):
        return self.joystick_method is None
