#!/usr/bin/python3

import numpy as np
import matplotlib.pyplot as plt

data = np.loadtxt('state.csv', delimiter=',')

def plot(col, label):
    plt.subplot(5, 1, col+1)
    plt.plot(data[:,col])
    plt.plot(data[:,col+5])
    plt.ylabel(label)
    plt.legend(('mpu', 'bmi'))


plot(0, 'phi')
plot(1, 'dphi')

plot(2, 'theta')
plot(3, 'dtheta')

plot(4, 'dpsi')

plt.show()
