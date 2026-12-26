/**
 * Copyright (C) 2026 Simon D. Levy
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdint.h>
#include <string.h>

namespace hf {

    class VehicleState {

        public:

            float x;       // positive forward
            float dx;      // positive forward
            float y;       // positive rightward
            float dy;      // positive rightward
            float z;       // positive upward
            float dz;      // positive upward
            float phi;     // positive roll right
            float dphi;    // positive roll right
            float theta;   // positive nose down
            float dtheta;  // positive nose down
            float psi;     // positive nose right
            float dpsi;    // positive nose right

            VehicleState() = default;

            VehicleState
                (const float x,
                 const float dx,
                 const float y,
                 const float dy,
                 const float z,
                 const float dz,
                 const float phi,
                 const float dphi,
                 const float theta,
                 const float dtheta,
                 const float psi,
                 const float dpsi) 
                : 
                    x(x),
                    dx(dx),
                    y(y),
                    dy(dy),
                    z(z),
                    dz(dz),
                    phi(phi),
                    dphi(dphi),
                    theta(theta),
                    dtheta(dtheta),
                    psi(psi),
                    dpsi(dpsi) {}

            // For initializing pose
            VehicleState
                (const float x,
                 const float y,
                 const float z,
                 const float phi,
                 const float theta,
                 const float psi)
                : 
                    x(x),
                    dx(0),
                    y(y),
                    dy(0),
                    z(z),
                    dz(0),
                    phi(phi),
                    dphi(0),
                    theta(theta),
                    dtheta(0),
                    psi(psi),
                    dpsi(0) {}

            VehicleState& operator=(const VehicleState& other) = default;
    };

    typedef enum {

        kModeIdle,
        kModeArmed,
        kModeHover, // alt-hold (and pos-hold)
        kModeAutopilot,
        kModePanic

    } Mode;

    class Axes {

        public:

            float thrust;  // positve upward
            float roll;    // positive roll right
            float pitch;   // positive nose down
            float yaw;     // positive nose right

            Axes() = default;

            Axes
                (const float t, const float r, const float p, const float y) 
                : thrust(t), roll(r), pitch(p), yaw(y) {}

            Axes& operator=(const Axes& other) = default;

            Axes operator*(const float s) const
            {
                return {s * thrust, s * roll, s * pitch, s * yaw};
            }

            static auto Scale(const Axes & a, const float s) -> Axes
            {
                return Axes(
                        a.thrust * s, 
                        a.roll * s, 
                        a.pitch * s, 
                        a.yaw * s);
            }
    };
}
