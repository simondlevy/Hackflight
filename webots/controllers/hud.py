'''
   Hackflight simulator heads-up display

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

from time import time


class HUD:

    BG_COLOR = 0x1E1E1E
    BG_ALPHA = 0.85  # 0.0 (transparent) to 1.0 (opaque)
    CROSSHAIR_LEN = 110
    LEFT_STICK_X = 120
    RIGHT_STICK_X = 400
    STICK_LABEL_FONT_SIZE = 25
    CONTROL_LEVEL_X = 600
    ALT_HOLD_Y = 75
    POS_HOLD_Y = 200
    CONTROL_LEVEL_FONT_SIZE = 30
    CONTROL_LEVEL_COLOR_ON = 0xFF0000
    CONTROL_LEVEL_COLOR_OFF = 0x555555
    CROSSHAIR_THICKNESS = 3
    CROSSHAIR_COLOR = 0x888888
    STICK_LABEL_COLOR = 0xFFFFFF
    LEFT_STICK_COLOR = 0x00EEFF
    RIGHT_STICK_COLOR = 0xFFAB00
    CROSSHAIR_DOT_RADIUS = 10
    BORDER_COLOR = 0x00FFFF
    FIRST_SEPARATOR_X = 550
    SECOND_SEPARATOR_X = 850
    THIRD_SEPARATOR_X = 1200
    ALTITUDE_X = 870
    ALTITUDE_Y = 140
    ALTITUDE_FONT_SIZE = 30
    ALTITUDE_COLOR = 0xFFFFFF
    WIND_X = 1375
    WIND_COLOR = 0x00FF00
    CROSSHAIR_LABEL_X_PIX_PER_CHAR = 8
    CROSSHAIR_LABEL_Y_OFFSET = 30
    WIND_SPEED_MAX_KPH = 30
    WIND_SPEED_FONT_SIZE = 20

    def __init__(self, robot):

        self.display = robot.getDevice('display')

        self.width = self.display.getWidth()
        self.height = self.display.getHeight()

        self.gps = robot.getDevice("gps")
        self.gps.enable(int(robot.getBasicTimeStep()))

        self.time_prev = None
        self.z_prev = None

    def show(self, control_level, sticks, pid_pos_hold_level, wind_speed):

        # Clear background
        self.display.setColor(self.BG_COLOR)
        self.display.setAlpha(self.BG_ALPHA)
        self.display.fillRectangle(0, 0, self.width, self.height)

        # Reset alpha to fully opaque for foreground elements
        self.display.setAlpha(1.0)

        self._showStick(sticks[3], sticks[0],
                        self.LEFT_STICK_X, 'THR/YAW',
                        self.LEFT_STICK_COLOR)

        self._showStick(sticks[1], sticks[2],
                        self.RIGHT_STICK_X, 'PIT/ROL',
                        self.RIGHT_STICK_COLOR)

        self._drawSeparator(self.FIRST_SEPARATOR_X)

        self._showControlLevel('ALT-HOLD', self.ALT_HOLD_Y, True)

        self._showControlLevel('POS-HOLD', self.POS_HOLD_Y, control_level ==
                               pid_pos_hold_level)

        self._drawSeparator(self.SECOND_SEPARATOR_X)

        self._showAltitude()

        self._drawSeparator(self.THIRD_SEPARATOR_X)

        ws_e = wind_speed[1]
        ws_n = wind_speed[0]

        self._showCrosshair(self._normalizeWindSpeed(ws_e),
                            self._normalizeWindSpeed(ws_n),
                            self.WIND_X,
                            ('WIND kph: ' +
                             self._windSignToName(ws_n, 'NS') + ',' +
                             self._windSignToName(ws_e, 'EW')),
                            self.WIND_COLOR,
                            self.WIND_COLOR)

    def _showAltitude(self):

        z = self.gps.getValues()[2]

        time_curr = time()
        dz = (0 if self.time_prev is None
              else (z - self.z_prev) / (time_curr - self.time_prev))
        self.time_prev = time_curr
        self.z_prev = z

        self._drawText('Alttude=%3.2fm' % z,
                       self.ALTITUDE_X,
                       self.height / 3.5,
                       self.ALTITUDE_COLOR, self.ALTITUDE_FONT_SIZE)

        self._drawText('Climb=%+3.2fm/s' % dz, 
                       self.ALTITUDE_X,
                       2 * self.height / 3,
                       self.ALTITUDE_COLOR, self.ALTITUDE_FONT_SIZE)

    def _windSignToName(self, val, names):
        return ('%2d %s' % (abs(val), names[0] if val < 0 else names[1]))

    def _normalizeWindSpeed(self, ws):
        return ws / self.WIND_SPEED_MAX_KPH

    def _drawSeparator(self, x):

        self.display.setColor(self.BORDER_COLOR)
        self.display.drawLine(x+1, 0, x+1, self.height)

    def _showControlLevel(self, name, pos_y, is_on):

        self._drawText(name, self.CONTROL_LEVEL_X, pos_y,
                       (self.CONTROL_LEVEL_COLOR_ON if is_on else
                        self.CONTROL_LEVEL_COLOR_OFF),
                       self.CONTROL_LEVEL_FONT_SIZE)

    def _showStick(self, value_x, value_y, ctrx, label, indicator_color):

        self._showCrosshair(value_x, value_y, ctrx, label,
                            self.STICK_LABEL_COLOR, indicator_color)

    def _showCrosshair(self, value_x, value_y,
                       ctrx, label, font_color, indicator_color):

        self._drawText(label,
                       (ctrx-len(label) *
                        self.CROSSHAIR_LABEL_X_PIX_PER_CHAR),
                       self.height-self.CROSSHAIR_LABEL_Y_OFFSET,
                       font_color, self.STICK_LABEL_FONT_SIZE)

        self.display.setColor(self.CROSSHAIR_COLOR)
        h2 = self.height / 2
        half = self.CROSSHAIR_THICKNESS // 2

        x1 = ctrx - self.CROSSHAIR_LEN
        x2 = ctrx + self.CROSSHAIR_LEN
        self.display.fillRectangle(x1, h2 - half, abs(x2 - x1) + 1,
                                   self.CROSSHAIR_THICKNESS)

        y1 = h2 - self.CROSSHAIR_LEN
        y2 = h2 + self.CROSSHAIR_LEN
        self.display.fillRectangle(ctrx - half, y1,
                                   self.CROSSHAIR_THICKNESS,
                                   abs(y2 - y1) + 1)

        self.display.setColor(indicator_color)
        self.display.fillOval(ctrx + self.CROSSHAIR_LEN * value_x,
                              self.height/2 - self.CROSSHAIR_LEN * value_y,
                              self.CROSSHAIR_DOT_RADIUS,
                              self.CROSSHAIR_DOT_RADIUS)

    def _drawText(self, text, x, y, color, size):

        self.display.setFont('Arial', size, True)
        self.display.setColor(color)
        self.display.drawText(text, x, y)
