/* 
   Simple VRML parser for Webots .wbt world files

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

#include <sim/sensing/math.hpp>
#include <sim/sensing/parsers/webots/utils.hpp>
#include <sim/sensing/obstacles/wall.hpp>
#include <sim/sensing/world.hpp>

namespace hf {

    class WorldParser {

        public:

            static bool parse(
                    const string world_file_name,
                    World & world,
                    const string robot_path="")
            {
                ifstream file(world_file_name);

                if (file.is_open()) {

                    string line = {};
                    Wall wall = {};
                    bool in_robot = false;
                    bool in_wall = false;

                    world.y_inverted = true;

                    while (getline(file, line)) {

                        if (ParserUtils::string_contains(line, "Wall {")) {
                            in_wall = true;
                        }

                        if (in_wall) {

                            parseWall(line, wall);

                            if (endOfBlock(line)) {
                                world.walls.push_back(Wall(wall));
                                in_wall = false;
                            }
                        }

                        if (robot_path.size() > 0) {
                            size_t slash_pos = robot_path.rfind('/');
                            size_t dot_pos = robot_path.rfind('.');
                            const auto robot_name = robot_path.substr(slash_pos+1, dot_pos-slash_pos-1);
                            if( ParserUtils::string_contains(line, robot_name.c_str()) &&
                                    ParserUtils::string_contains(line, "{")) {
                                in_robot = true;
                            }
                        }

                        if (in_robot) {

                            parseRobot(line, world);

                            if (endOfBlock(line)) {
                                in_robot = false;
                            }

                        }
                    }
                }

                else {
                    fprintf(stderr, "Unable to open file %s for input\n",
                            world_file_name.c_str());
                    return false;
                }

                return true;
            }

        private:

            static bool endOfBlock(const string line) {

                return ParserUtils::string_contains(line, "}");
            }

            static void parseWall(const string line, Wall & wall)
            {
                ParserUtils::try_parse_vec3(line, "translation",
                        wall.translation);

                ParserUtils::try_parse_rotation(line, "rotation",
                        wall.rotation);

                ParserUtils::try_parse_vec3(line, "size",
                        wall.size);

                ParserUtils::try_parse_name(line, wall.name);
            }

            static void parseRobot(const string line, World & world)
            {
                Vec3 trans = {};
                if (ParserUtils::try_parse_vec3(line, "translation",
                            trans)) {
                    world.robotPose.loc.x = trans.x;
                    world.robotPose.loc.y = -trans.y;
                    world.robotPose.loc.z = trans.z;
                }

                Rotation rot = {};
                if (ParserUtils::try_parse_rotation(line, "rotation",
                            rot)) {
                    Vec3 euler = {};
                    rotation_to_euler(rot, euler);
                    world.robotPose.rot.x = euler.x;
                    world.robotPose.rot.y = euler.z;
                    world.robotPose.rot.z = -euler.y;
                }

            }

    };
}
