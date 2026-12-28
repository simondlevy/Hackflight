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

    class Pose {

        public:

            float x;       // positive forward
            float y;       // positive rightward
            float z;       // positive upward
            float dz;      // positive upward
            float phi;     // positive roll right
            float theta;   // positive nose down
            float psi;     // positive nose right

            Pose() = default;

            Pose (const float x, const float y, const float z,
                  const float phi, const float theta, const float psi) :
                x(x), y(y), z(z), phi(phi), theta(theta), psi(psi) {}

            Pose& operator=(const Pose& other) = default;

            Pose operator*(const float scalar) const
            {
                return {scalar*x, scalar*y, scalar*z,
                        scalar*phi, scalar*theta, scalar*psi};
            }

            Pose operator+(const Pose & other) const
            {
                return {x+other.x, y+other.y, z+other.z, phi+other.phi, 
                        theta+other.theta, psi+other.psi};
            }

    }; // class Pose


    class VehicleState {

        public:

            Pose pose;
            Pose dpose;

            VehicleState() = default;

            VehicleState(const VehicleState & other) = default;

            VehicleState(Pose pose, Pose dpose) : pose(pose), dpose(dpose) {}

            VehicleState operator+(const VehicleState & other) const
            {
                return {pose+other.pose, dpose+other.dpose};
            }

            VehicleState operator*(const float scalar) const
            {
                return VehicleState(pose*scalar, dpose*scalar);
            }

};

    typedef enum {

        kModeIdle,
        kModeArmed,
        kModeHover, // alt-hold (and pos-hold)
        kModeAutopilot,
        kModePanic

    } Mode;

    class Axes4 {

        public:

            float thrust;  // positve upward
            float roll;    // positive roll right
            float pitch;   // positive nose down
            float yaw;     // positive nose right

            Axes4() = default;

            Axes4
                (const float t, const float r, const float p, const float y) 
                : thrust(t), roll(r), pitch(p), yaw(y) {}

            Axes4& operator=(const Axes4& other) = default;

            Axes4 operator*(const float s) const
            {
                return {s*thrust, s*roll, s*pitch, s*yaw};
            }
    };
}
