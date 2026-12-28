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

namespace hf {

    class ThreeAxis {

        public:

            float x;
            float y;
            float z;

            ThreeAxis() = default;

            ThreeAxis(const float x, const float y, const float z) 
                : x(x), y(y), z(z) {}

            ThreeAxis& operator=(const ThreeAxis& other) = default;

            ThreeAxis operator+(const ThreeAxis& other) const
            {
                return ThreeAxis(x+other.x, y+other.y, z+other.z);
            }

            ThreeAxis operator-(const ThreeAxis& other) const
            {
                return ThreeAxis(x-other.x, y-other.y, z-other.z);
            }

            ThreeAxis operator*(const ThreeAxis& other) const
            {
                return ThreeAxis(x*other.x, y*other.y, z*other.z);
            }

            ThreeAxis operator*(const float v) const
            {
                return ThreeAxis(x*v, y*v, z*v);
            }

            ThreeAxis operator/(const float d) const
            {
                return ThreeAxis(x/d, y/d, z/d);
            }

            bool operator<(const float v) const
            {
                return x < v && y < v && z < v;
            }
    };

    class Pose {

        public:

            ThreeAxis loc; // positive forward, rightward, upward
            ThreeAxis rot; // positive roll right, nose down, nose right

            Pose() = default;

            Pose (const ThreeAxis & loc, const ThreeAxis & rot) : loc(loc), rot(rot) {}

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
