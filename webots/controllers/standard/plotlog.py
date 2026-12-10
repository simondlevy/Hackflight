#!/usr/bin/python3

import numpy as np
import matplotlib.pyplot as plt

def plot(values, index, label):
    plt.subplot(3, 1, index+1)
    plt.plot(values[:,index])
    plt.ylabel(label)

def main():

    data = np.loadtxt('log.csv', delimiter=',', skiprows=1)

    poses = data[:,5:]

    plot(poses, 0, 'X(m)')
    plot(poses, 1, 'Y(m)')
    plot(poses, 2, 'Z(m)')

    plt.show()



main()
