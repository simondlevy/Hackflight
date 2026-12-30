#!/usr/bin/env python3

'''
   Copyright (c) 2026 Simon D. Levy

   This file is part of Hackflight.

   Hackflight is free software: you can redistribute it and/or modify it under
   the terms of the GNU General Public License as published by the Free
   Software Foundation, either version 3 of the License, or (at your option)
   any later version.

   Hackflight is distributed in the hope that it will be useful, but WITHOUT
   ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
   FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
   more details.

   You should have received a copy of the GNU General Public License along with
   Hackflight. If not, see <https://www.gnu.org/licenses/>.
'''

from setuptools import setup

setup(name='gymcopter',
      version='0.1',
      install_requires=['gymnasium', 'numpy', 'matplotlib', 'pybind11'],
      description='Gym environment for multicopters',
      packages=['gymcopter',
                'gymcopter.dynamics',
                'gymcopter.vehicles',
                'gymcopter.envs'],
      author='Simon D. Levy',
      author_email='simon.d.levy@gmail.com',
      url='https://github.com/simondlevy/hackflight/gym',
      license='GPL-3',
      platforms='Linux; Windows; OS X')
