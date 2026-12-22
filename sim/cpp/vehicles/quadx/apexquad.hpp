/*
 * Copyright (C) 2024 Simon D. Levy
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http:--www.gnu.org/licenses/>.
 */


#pragma once

// Main hackflight
#include <datatypes.hpp>
#include <mixers/quadx.hpp>

// Sim
#include <vehicles/quadx.hpp>

namespace hf {

    class ApexQuad {

        public:

            static constexpr Dynamics::VehicleParams kVehicleParams = {

                // Crucial values
                7.4,      // battery voltage
                4,        // number of motors
                7000,     // motor kV
                9.0e-2,   // mass [kg]
                5.0e-2,   // arm length L [m]

                // Reverse-engineered
                4.1e-4,   // I [kg*m^2] for pitch, roll, yaw
                9.75e-9, // drag coefficient D [T=d*w^2] for yaw

                // For display
                0.014,   // leg height [m]
            };

            static auto Run(const Axes & setpoint) -> Axes
            {
                printf("roll=%+f\n", setpoint.roll);

                return QuadX::Run(kVehicleParams, setpoint, 1);
            }

    }; // class ApexQuad

} // namespace hf
