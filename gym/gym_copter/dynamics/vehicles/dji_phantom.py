'''
    Vehicle constants for DJI Phantom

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

    You should have received a copy of the GNU General Public License along
    with Hackflight. If not, see <https://www.gnu.org/licenses/>.  Copyright
    //(C) 2023 Simon D. Levy
'''

vehicle_params = {

    # Estimated
    'B': 5.E-03,  # force constatnt [F=b*w^2]
    'D': 2.E-06,  # torque constant [T=d*w^2]

    # https:#www.dji.com/phantom-4/info
    'M': 1.380,  # mass [kg]
    'L': 0.350,  # arm length [m]

    # Estimated
    'Ix': 2,       # [kg*m^2]
    'Iy': 2,       # [kg*m^2]
    'Iz': 3,       # [kg*m^2]
    'Jr': 38E-04,  # prop inertial [kg*m^2]

    'maxrpm': 15000
}
