/* 
 * API supporting different types of closed-loop control
 * 
 * Copyright (C) 2026 Simon D. Levy
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http:--www.gnu.org/licenses/>.
 */

#pragma once

#include <datatypes.hpp>
#include <num.hpp>
#include <sim/dynamics.hpp>

namespace hf {

    class Controller {

        public:

            static auto Run(
                    const bool airborne,
                    const float dt,
                    const Mode mode,
                    const State & state,
                    const Vec4 & setpoint_in
                    ) -> Vec4
            {
                (void)airborne;
                (void)dt;
                (void)mode;
                (void)state;
                (void)setpoint_in;

                return {0, 0, 0, 0};
            }
    };
} 
