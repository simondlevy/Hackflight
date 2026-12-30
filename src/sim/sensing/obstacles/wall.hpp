/* 
   Simple class for wall obstacles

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

#include <stdio.h>

#include <string>
using namespace std;

namespace hf {

    class Wall {

        public:

            Vec3 translation;
            Vec4 rotation;
            Vec3 size;
            string name;

            Wall()
            {
                rotation.w = 0;
                rotation.x = 0;
                rotation.y = 1;
                rotation.z = 0;
            }

            Wall(const Wall & other) :
                translation(other.translation),rotation(other.rotation),
                size(other.size), name(other.name) { }

            Wall& operator=(const Wall&) = default;

            void dump()
            {
                printf("Wall: \n");
                printf("  translation: x=%+3.3fm y=%+3.3fm z=%+3.3fm\n",
                        translation.x, translation.y, translation.z);
                printf("  rotation: x=%+3.3f y=%+3.3f z=%+3.3f alpha=%+3.3fr\n",
                        rotation.w, rotation.x, rotation.y, rotation.z);
                printf("  size: x=%3.3fm y=%3.3fm z=%3.3fm\n",
                        size.x, size.y, size.z);
                printf("\n");
            }
    };

}
