/* 
   Simple world representation for robot simulation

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

#include <vector>
using namespace std;

#include <sim/sensing/math.hpp>
#include <sim/sensing/obstacles/wall.hpp>

namespace hf {

    class World {

        friend class WorldParser;
        friend class Rangefinder;
        friend class CollisionDetector;

        public:

            Pose robotPose;

        private:

            vector<Wall> walls;

            bool y_inverted;

            auto adjust_location(const Vec3 & loc) -> Vec3
            {
                return Vec3(loc.x, yinvert(loc.y), loc.z);
            }

            auto adjust_pose(const Pose & pose) -> Pose
            {
                const auto loc = pose.loc;
                const auto rot = pose.rot;
                return Pose({loc.x, yinvert(loc.y), loc.z},
                            {rot.x, rot.y, rot.z});
            }

            auto yinvert(const float y) -> float
            {
                return y_inverted ? -y : y;
            }

            // Arbitrary limits
            static constexpr float COLLISION_TOLERANCE_M = 0.05;

            static bool intersect_with_wall_at_azimuth(
                    const Vec3 & robot_location,
                    const Wall & wall,
                    const float azimuth)
            {
                return intersect_with_wall(
                        robot_location,
                        azimuth,
                        0, // elevation
                        wall)

                    < COLLISION_TOLERANCE_M;
            }

         public:

            auto collided(const Vec3 & robot_location,
                    const bool debug=false) -> bool
            {
                const auto robloc = adjust_location(robot_location);

                for (auto wall : walls) {

                    if (
                            intersect_with_wall_at_azimuth(robloc, wall, 0) 
                            || intersect_with_wall_at_azimuth(robloc, wall, M_PI/2)
                            || intersect_with_wall_at_azimuth(robloc, wall, M_PI) 
                            || intersect_with_wall_at_azimuth(robloc, wall, 3*M_PI/2)
                       ) 
                    {
                        if (debug) {
                            printf("collided with wall: %s\n", wall.name.c_str());
                        }
                        return true;
                    }
                }

                return false;
            }


            auto getRobotPose() -> Pose
            {
                return robotPose;
            }

            void dump()
            {
                for (auto wall : walls) {
                    wall.dump();
                }
            }

    };
}
