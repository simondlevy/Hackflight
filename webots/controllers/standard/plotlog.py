#!/usr/bin/python3

import numpy as np
import matplotlib.pyplot as plt


def plot(data, index, row, label, ymin, ymax):
    plt.subplot(8, 1, row)
    plt.plot(data[:, index])
    plt.ylabel(label)
    plt.ylim((ymin, ymax))


def plot_channel(data, index, row, label):
    plot(data, index, row, label, -1.1, +1.1)


def plot_xy(data, index, row, label):
    plot(data, index, row, label + '(m)', -5, +5)


def main():

    data = np.loadtxt('log.csv', delimiter=',', skiprows=1)

    plot(data, 0, 1, 'Mode', 0, 2.1)

    plot_channel(data, 1, 2, 'Thr')
    plot_channel(data, 2, 3, 'Rol')
    plot_channel(data, 3, 4, 'Pit')
    plot_channel(data, 4, 5, 'Yaw')

    plot_xy(data, 5, 6, 'X')
    plot_xy(data, 6, 7, 'Y')

    plot(data, 7, 8, 'Z(m)', 0, 2)

    plt.show()


main()
