#!/usr/bin/python3
'''
   Sim log visualizer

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


import numpy as np
import matplotlib.pyplot as plt


def main():

    data = np.loadtxt('log.csv', delimiter=',', skiprows=1)

    time = data[:, 0]

    plt.subplot(2, 1, 1)
    plt.plot(time, data[:, 6])
    plt.ylabel('Thrust')
    plt.ylim((0, 1))

    plt.subplot(2, 1, 2)
    plt.plot(time, data[:, 12])
    plt.ylabel('Z(m)')

    plt.xlabel('Time (sec)')

    plt.show()


main()
