/* 
   Datatypes for simulation

   Copyright (C) 2025 Simon D. Levy

   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, in version 3.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program. If not, see <http:--www.gnu.org/licenses/>.
 */

#pragma once

namespace hf {

    // https://www.cyberbotics.com/doc/reference/transform?version=cyberbotics:R2019a-rev1
    class Rotation {
        public:
            float x, y, z, alpha;
            Rotation() = default;
            Rotation& operator=(const Rotation&) = default;
            Rotation(const Rotation & other)
                : x(other.x), y(other.y), z(other.z), alpha(other.alpha) {}
    };
};
