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

from sys import path, argv

path.append('..')
from interaction import Interaction
from quadprops import start_propellers


def main():

    poshold = True if argv[1] == "true" else False

    support_windspeed = True if argv[2] == "true" else False

    interaction = Interaction()

    start_propellers(interaction.robot)

    while True:
        if not interaction.step(poshold, support_windspeed):
            break


main()
