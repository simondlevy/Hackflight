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

    class Vec2 {

        public:

            float x, y;

            Vec2() = default;

            Vec2(const float x, const float y) : x(x), y(y) {}

            Vec2& operator=(const Vec2& v) = default;

            Vec2 operator+(const Vec2& v) const {return {x+v.x, y+v.y};}
            Vec2 operator-(const Vec2& v) const {return {x-v.x, y-v.y};}
            Vec2 operator*(const Vec2& v) const {return {x*v.x, y*v.y};}
            Vec2 operator*(const float s) const {return {x*s, y*s};}
            Vec2 operator/(const float s) const {return {x/s, y/s};}
    };

    class Vec3 {

        public:

            float x, y, z;

            Vec3() = default;

            Vec3(const float x, const float y, const float z) 
                : x(x), y(y), z(z) {}

            Vec3& operator=(const Vec3& v) = default;

            Vec3 operator+(const Vec3& v) const {return {x+v.x, y+v.y, z+v.z};}
            Vec3 operator-(const Vec3& v) const {return {x-v.x, y-v.y, z-v.z};}
            Vec3 operator*(const Vec3& v) const {return {x*v.x, y*v.y, z*v.z};}
            Vec3 operator*(const float s) const {return {x*s, y*s, z*s};}
            Vec3 operator/(const float s) const {return {x/s, y/s, z/s};}

            bool operator<(const float v) const
            {
                return x < v && y < v && z < v;
            }
    };

    class Vec4 {

        public:

            float w, x, y, z;

            Vec4() = default;

            Vec4
                (const float w, const float x, const float y, const float z) 
                : w(w), x(x), y(y), z(z) {}

            Vec4& operator=(const Vec4& other) = default;

            Vec4 operator*(const float s) const {return {w*s, x*s, y*s, z*s};}
            Vec4 operator/(const float s) const {return {w/s, x/s, y/s, z/s};}
    };


    class Pose {

        public:

            Vec3 loc; // positive forward, rightward, upward
            Vec3 rot; // positive roll right, nose down, nose right

            Pose() = default;

            Pose (const Vec3 & loc, const Vec3 & rot) : loc(loc), rot(rot) {}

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

            // Pose and its first temporal derivative
            Pose pose, dpose;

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

    static auto thrust(const Vec4 & v)  { return v.w; }
    static auto roll(const Vec4 & v)  { return v.x; }
    static auto pitch(const Vec4 & v)  { return v.y; }
    static auto yaw(const Vec4 & v)  { return v.z; }
}
