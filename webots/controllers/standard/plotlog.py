#!/usr/bin/python3

import numpy as np
import matplotlib.pyplot as plt


def plot(data, index, label, ymin, ymax):
    plt.subplot(8, 1, index)
    plt.plot(data[:,0], data[:, index])
    plt.ylabel(label)
    plt.ylim((ymin, ymax))


def plot_channel(data, index, label):
    plot(data, index, label, -1.1, +1.1)


def plot_xy(data, index, label):
    plot(data, index, label + '(m)', -5, +5)


def main():

    data = np.loadtxt('log.csv', delimiter=',', skiprows=1)

    plot(data, 1, 'Mode', 0, 2.1)

    plot_channel(data, 2, 'Thr')
    plot_channel(data, 3, 'Rol')
    plot_channel(data, 4, 'Pit')
    plot_channel(data, 5, 'Yaw')

    plot_xy(data, 6, 'X')
    plot_xy(data, 7, 'Y')

    plot(data, 8, 'Z(m)', 0, 2)

    plt.xlabel('Time (sec)')

    plt.show()


main()
