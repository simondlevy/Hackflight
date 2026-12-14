#!/usr/bin/env python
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


def plot(data, index, label, lo, hi):
    plt.subplot(8, 1, index)
    time = data[:, 0]
    plt.plot(time, data[:, index])
    plt.ylabel(label)
    plt.ylim((lo, hi))


def plot_channel(data, index, label):
    plt.subplot(8, 1, index)
    time = data[:, 0]
    plt.plot(time, data[:, index])
    plt.plot(time, data[:, index+4])
    plt.ylabel(label)
    plt.ylim((-1.1,+1.1))



def plot_position(data, index, label, lo=-5, hi=+5):
    plt.subplot(8, 1, index)
    time = data[:, 0]
    plt.plot(time, data[:, index])
    plt.ylabel(label + '(m)')
    plt.ylim((lo, hi))


def main():

    data = np.loadtxt('log.csv', delimiter=',', skiprows=1)

    plot(data, 1, 'Mode', 0, 2.1)

    plot_channel(data, 2, 'Thr')
    plot_channel(data, 3, 'Rol')
    plot_channel(data, 4, 'Pit')
    plot_channel(data, 5, 'Yaw')

    plot_position(data, 6, 'X')
    plot_position(data, 7, 'Y')
    plot_position(data, 8, 'Z(m)', 0, 2)

    plt.xlabel('Time (sec)')

    plt.show()


main()
