/* 
 *  PID controller implementation of closed-loop control
 *
 *  Copyright (C) 2025 Simon D. Levy
 *
 *  This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 *  This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http:--www.gnu.org/licenses/>.
 */

#include <control.hpp>
#include <pidcontrol.hpp>

namespace hf {

    auto RunController(
            const bool airborne,
            const Mode mode,
            const float dt,
            const State & state,
            const Vec4 & cmd_setpoint,
            const Controller::Level control_level) -> Vec4
    {
        static PidController pid_controller_;

        pid_controller_ = PidController::Run( pid_controller_, airborne, dt,
                mode, state, cmd_setpoint, control_level);

        return PidController::GetSetpoint(pid_controller_);
    }
}


