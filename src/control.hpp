/**
 * Copyright (C) 2027 Simon D. Levy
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

#include <datatypes.hpp>

namespace hf {

    class Controller {

        public:

            typedef enum {

                kLevelStabilize,
                kLevelAltHold,
                kLevelPosHold

            } Level;
    };

    auto RunController(
            const bool airborne,
            const Mode mode,
            const float dt,
            const State & state,
            const Vec4 & setpoint_in,
            const Controller::Level control_level) -> Vec4;
}
