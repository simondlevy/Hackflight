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

#include <dynamics.hpp>

namespace hf {

    class QuadX {

        public:

            static auto Run(
                    const Dynamics::VehicleParams vparams,
                    const Setpoint & setpoint) -> Setpoint
            {
                static QuadXMixer mixer_;

                // XXX can we put roll, pitch scaledown into vehicle params?
                const Setpoint new_setpoint = {
                    setpoint.thrust,
                    setpoint.roll / 1000,
                    setpoint.pitch / 1000,
                    setpoint.yaw
                };

                // Run mixer on setpoint to get motor spins
                mixer_ = hf::QuadXMixer::Run(new_setpoint);

                // Turn motors spins into individual motor thrusts
                const auto o_rr_cw  = GetMotorThrust(vparams, mixer_.rr_cw);
                const auto o_rf_ccw = GetMotorThrust(vparams, mixer_.rf_ccw);
                const auto o_lr_ccw = GetMotorThrust(vparams, mixer_.lr_ccw);
                const auto o_lr_cw  = GetMotorThrust(vparams, mixer_.lf_cw);

                // Return forces along each axis (thrust, roll, pitch, yaw)
                return Setpoint(
                         o_rr_cw + o_rf_ccw + o_lr_ccw + o_lr_cw,
                        -o_rr_cw - o_rf_ccw + o_lr_ccw + o_lr_cw,
                         o_rr_cw - o_rf_ccw + o_lr_ccw - o_lr_cw,
                         o_rr_cw - o_rf_ccw - o_lr_ccw + o_lr_cw);
            }

        private:

            static auto GetMotorThrust(
                    const Dynamics::VehicleParams & vparams,
                    const float motor) -> float
            {
                const auto rpm = Dynamics::GetMotorRpm(vparams, motor);

                return Dynamics::RpmToOmegaSquared(rpm);
            }

    }; // class QuadX

} // namespace hf
