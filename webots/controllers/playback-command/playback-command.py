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
import numpy as np

sys.path.append('..')
from quadprops import start_propellers
from comms import Comms


def main():

    comms = Comms()

    start_propellers(comms.robot)

    data = np.loadtxt(sys.argv[1], delimiter=",", skiprows=1)

    comms.begin()

    for vals in data:

        mode = int(vals[1])

        modename = ('idle', 'armed', 'hover', 'auto')[mode]

        print('time=%3.2f mode=%s thr=%3.3f rol=%+3.3f pit=%+3.3f yaw=%+3.3f' %
              (vals[0], modename, *vals[2:6]))

        # message = (mode, *vals[2:6])

        message = (mode, 2, *vals[2:6], 0, 0)

        if comms.step(message) == -1:
            break


main()
