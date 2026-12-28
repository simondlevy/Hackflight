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

    class Axes3 {

        public:

            float x;
            float y;
            float z;

            Axes3() = default;

            Axes3 (const float x, const float y, const float z) 
                : x(x), y(y), z(z) {}

            Axes3& operator=(const Axes3& other) = default;

            Axes3 operator*(const float scalar) const
            {
                return {scalar*x, scalar*y, scalar*z};
            }

            Axes3 operator+(const Axes3 & other) const
            {
                return {x+other.x, y+other.y, z+other.z};
            }
    };

    class Pose {

        public:

            Axes3 loc; // positive forward, rightward, upward
            Axes3 rot; // positive roll right, nose down, nose right

            Pose() = default;

            Pose (const Axes3 & loc, const Axes3 & rot) : loc(loc), rot(rot) {}

            Pose& operator=(const Pose& other) = default;

            Pose operator*(const float scalar) const
            {
                return {loc*scalar, rot*scalar};
            }

            Pose operator+(const Pose & other) const
            {
                return {{loc+other.loc}, {rot+other.rot}};
            }

    };

    class State {

        public:

            Pose pose;
            Pose dpose;

            State() = default;

            State(const State & other) = default;

            State(Pose pose, Pose dpose) : pose(pose), dpose(dpose) {}

            State operator+(const State & other) const
            {
                return {pose+other.pose, dpose+other.dpose};
            }

            State operator*(const float scalar) const
            {
                return State(pose*scalar, dpose*scalar);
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
