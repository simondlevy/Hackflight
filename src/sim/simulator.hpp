/* 
 * Platform-independent support for fast simulator loop (PID control and
 * dynamics)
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

#include <string>

#include <stdio.h>
#include <time.h>

#include <datatypes.hpp>
#include <num.hpp>
#include <pidcontrol.hpp>
#include <sim/dynamics.hpp>

namespace hf {

    class Simulator {

        private:

            static constexpr float kDynamicsFreq = 1e5; // Hz
            static constexpr float kPidFastFreq = 500; // 1024 Plank 
            static constexpr float kPidSlowFreq = 100;

        public:

            class Pose {

                public:

                    float x;       // positive forward
                    float y;       // positive rightward
                    float z;       // positive upward
                    float phi;     // positive roll right
                    float theta;   // positive nose down
                    float psi;     // positive nose right

                    Pose() = default;

                    Pose(const Pose & other) = default;

                    Pose(
                            const float x, 
                            const float y,
                            const float z, 
                            const float phi, 
                            const float theta,
                            const float psi) 
                        : x(x), y(y), z(z), phi(phi), theta(theta), psi(psi) {}
            };
 
             typedef struct {

                 float north;
                 float east;

            } WindSpeed; 

            Simulator() = default;

            Simulator(const Pose & pose)
                : dynamics_(Dynamics(pose.x, pose.y, pose.z,
                            pose.phi, pose.theta, pose.psi)),
                pid_controller_(PidController()) {}

            Simulator(const Dynamics & dynamics,
                    const PidController & pid_controller)
                : dynamics_(dynamics), pid_controller_(pid_controller) {}

            static auto Step(
                    const Simulator & sim,
                    const Mode mode,
                    const Axes & cmd_setpoint,
                    Dynamics::EffectorFun effector_fun,
                    const Dynamics::VehicleParams & vehicle_params,
                    const WindSpeed & wind_speed,
                    const PidController::ControlLevel
                    control_level=PidController::kControlPosHold,
                    const float framerate=32) -> Simulator 
            {
                (void)wind_speed;  // XXX

                const auto dt = 1/(float)kPidFastFreq;

                auto pid_controller = sim.pid_controller_;

                auto dynamics = sim.dynamics_;

                // Run slow PID control in outer loop -------------------------
                for (uint32_t i=0; i<kPidSlowFreq/framerate; ++i) {

                    // Get vehicle state from dynamics 
                    const auto state = Dynamics::GetState(dynamics);

                    // Convert state values from radians to degrees for PID
                    // controllers
                    const auto vstate = RadiansToDegrees(state);

                    // Add windspeed
                    //const auto vstate = AddWindSpeed(vstate, wind_speed);

                    // Run fast PID control and mixer in middle loop ----------
                    for (uint32_t j=0; j<kPidFastFreq/kPidSlowFreq; ++j) {

                        // Run PID control to get new setpoint
                        pid_controller = PidController::Run(
                                pid_controller,
                                mode>kModeArmed, // airborne?
                                dt,
                                mode,
                                vstate,
                                cmd_setpoint,
                                control_level);

                        const auto pid_setpoint =
                            PidController::GetSetpoint(pid_controller);

                        //Report(mode, control_level, pid_setpoint);

                        // Run PID-control output through vehicle effector
                        // dynamics to get thrust, roll, pitch, yaw forces
                        const auto forces = effector_fun(pid_setpoint);

                        // Run dynamics in inner loop -------------------------
                        for (uint32_t k=0; k<kDynamicsFreq/kPidFastFreq; ++k) {
                            dynamics = Dynamics::Update(
                                    dynamics,
                                    vehicle_params,
                                    1/kDynamicsFreq, // dt
                                    forces);
                        }
                    }
                }

                return Simulator(dynamics, pid_controller);
            }

            static auto GetState(const Simulator & sim)
            {
                return Dynamics::GetState(sim.dynamics_);
            }

            static auto GetPidSetpoint(const Simulator & sim)
            {
                return PidController::GetSetpoint(sim.pid_controller_);
            }

        private:

            Dynamics dynamics_;

            PidController pid_controller_;

            static void Report(
                    const Mode mode,
                    const PidController::ControlLevel control_level,
                    const Axes & setpoint)
            {
                std::string mode_names[5] = {
                    "IDLE",
                    "ARMED",
                    "HOVER",
                    "AUTONOMOUS",
                    "PANIC"
                };

                std::string control_names[3] = {
                    "STABILIZE",
                    "ALT-HOLD",
                    "POS-HOLD"
                };

                printf("mode=%s control=%s thrust=%3.3f\n",
                        mode_names[mode].c_str(),
                        control_names[control_level].c_str(),
                        setpoint.thrust);
            }

            static auto RadiansToDegrees(VehicleState state) -> VehicleState
            {
                return VehicleState(
                        state.x,
                        state.dx,
                        state.y,
                        state.dy,
                        state.z,
                        state.dz,
                        Num::kRad2Deg * state.phi,
                        Num::kRad2Deg * state.dphi,
                        Num::kRad2Deg * state.theta,
                        Num::kRad2Deg * state.dtheta,
                        Num::kRad2Deg * state.psi,
                        Num::kRad2Deg * state.dpsi);
            }

            static auto AddWindSpeed(
                    const VehicleState & state,
                    const WindSpeed & wind_speed) -> VehicleState
            {
                return VehicleState(
                        state.x,
                        state.dx + KphToMps(wind_speed.north),
                        state.y,
                        state.dy - KphToMps(wind_speed.east),
                        state.z,
                        state.dz,
                        state.phi,
                        state.dphi,
                        state.theta,
                        state.dtheta,
                        state.psi,
                        state.dpsi);
            }

            static auto KphToMps(const float kph) -> float
            {
                return kph * 1000 / 3600;
            }
    };
}
