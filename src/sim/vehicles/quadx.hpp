/*
 * Copyright (C) 2024 Simon D. Levy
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
#include <mixers/quadx.hpp>
#include <sim/simulator.hpp>

namespace hf {

    class QuadX {

        public:

            static auto Run(
                    const Simulator::VehicleParams vparams,
                    const Axes4 & setpoint) -> Axes4
            {
                static QuadXMixer mixer_;

                // Run mixer on setpoint to get motor spins
                mixer_ = hf::QuadXMixer::Run(setpoint);

                // Turn motors spins into individual motor thrusts
                const auto o_rr_cw  = Simulator::GetMotorThrust(
                        vparams, mixer_.rr_cw);
                const auto o_rf_ccw = Simulator::GetMotorThrust(
                        vparams, mixer_.rf_ccw);
                const auto o_lr_ccw = Simulator::GetMotorThrust(
                        vparams, mixer_.lr_ccw);
                const auto o_lr_cw  = Simulator::GetMotorThrust(
                        vparams, mixer_.lf_cw);

                // Return forces along each axis (thrust, roll, pitch, yaw)
                return Axes4(
                         o_rr_cw + o_rf_ccw + o_lr_ccw + o_lr_cw,
                        -o_rr_cw - o_rf_ccw + o_lr_ccw + o_lr_cw,
                         o_rr_cw - o_rf_ccw + o_lr_ccw - o_lr_cw,
                         o_rr_cw - o_rf_ccw - o_lr_ccw + o_lr_cw);
            }

    }; // class QuadX

} // namespace hf
