#!/usr/bin/python3

import numpy as np
import matplotlib.pyplot as plt


def main():

    data = np.loadtxt('log.csv', delimiter=',', skiprows=1)

    poses = data[:,5:]

    plt.plot(poses[:,2])

    plt.show()



main()
