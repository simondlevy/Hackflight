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

            static constexpr float kPidFastFreq = 500; // 1024 Plank 
            static constexpr float kPidSlowFreq = 100;

            static constexpr float kDefaultFrameRate = 32;

        public:

            typedef Vec4 (*EffectorFun)(const Vec4 & setpoint);

            class Params {

                friend class Simulator;

                public:

                    Params(const Params & other) = default;

                    Params() = default;

                    Params(const Vec2& wind_speed,
                           const Dynamics::WorldParams & world_params,
                           const float frame_rate) 
                        : wind_speed(wind_speed),
                        world_params(world_params),
                        frame_rate(frame_rate) { }

                    Params(const Vec2& wind_speed)
                        : wind_speed(wind_speed),
                        world_params(Dynamics::kEarthParams),
                        frame_rate(kDefaultFrameRate) { }

                    Params(const float frame_rate)
                        : wind_speed({0,0}),
                        world_params(Dynamics::kEarthParams),
                        frame_rate(frame_rate) { }

                private:

                    Vec2 wind_speed;
                    Dynamics::WorldParams world_params;
                    float frame_rate;

                    static auto Defaults() -> Params
                    {
                        return Params(Vec2({0,0}),
                                Dynamics::kEarthParams, kDefaultFrameRate);
                    }
            };

            Simulator() = default;

            // This constructor allows us to start at an arbitrary position
            // on the ground or in the air
            Simulator(const Pose & pose, const bool airborne=false)
                : dynamics_(State(pose, Pose()), airborne),
                pid_controller_(PidController()) {}

            static auto Step(
                    const Simulator & sim,
                    const Mode mode,
                    const Vec4 & cmd_setpoint,
                    const EffectorFun effector_fun,
                    const Dynamics::VehicleParams & vehicle_params,
                    const PidController::ControlLevel pid_control_level,
                    const Params & params = Params::Defaults()) -> Simulator
            {
                // The loops below will update these
                auto pid_controller = sim.pid_controller_;
                auto dynamics = sim.dynamics_;

                // Run slow PID control in outer loop -------------------------
                for (uint32_t i=0; i<kPidSlowFreq/params.frame_rate; ++i) {

                    // Run fast PID control and mixer in middle loop ----------
                    for (uint32_t j=0; j<kPidFastFreq/kPidSlowFreq; ++j) {

                        // Run PID control to get new setpoint
                        pid_controller = PidController::Run(
                                pid_controller,
                                mode>kModeArmed, // airborne?
                                1/(float)kPidFastFreq, // dt
                                mode,RadiansToDegrees(dynamics.state),
                                cmd_setpoint, pid_control_level);

                        const auto pid_setpoint =
                            PidController::GetSetpoint(pid_controller);

                        //Report(mode, pid_control_level, pid_setpoint);

                        // Run PID-control output through vehicle effector
                        // dynamics to get thrust, roll, pitch, yaw forces
                        const auto forces = effector_fun(pid_setpoint);

                        // Run dynamics in inner loop -------------------------
                        for (uint32_t k=0;
                                k<Dynamics::kDefaultFreq/kPidFastFreq; ++k) {

                            dynamics = Dynamics::Update(
                                    dynamics,
                                    forces,
                                    vehicle_params,
                                    params.wind_speed,
                                    params.world_params);
                        }
                    }
                }

                return Simulator(dynamics, pid_controller);
            }

            static auto GetPose(const Simulator & sim) -> Pose
            {
                return sim.dynamics_.state.pose;
            }

            static auto GetPoseDerivative(const Simulator & sim) -> Pose
            {
                return sim.dynamics_.state.dpose;
            }

            static auto GetPidSetpoint(const Simulator & sim)
            {
                return PidController::GetSetpoint(sim.pid_controller_);
            }

            //private:

            Dynamics dynamics_;

            PidController pid_controller_;

            Simulator(
                    const Dynamics & dynamics,
                    const PidController & pid_controller)
                : dynamics_(dynamics), pid_controller_(pid_controller) {}

            static auto RadiansToDegrees(const State & state) -> State
            {
                return {RadiansToDegrees(state.pose),
                    RadiansToDegrees(state.dpose)};
            }

            static auto RadiansToDegrees(const Pose & pose) -> Pose
            {
                return {pose.loc, pose.rot * Num::kRad2Deg};
            }

            static void Report(
                    const Mode mode,
                    const PidController::ControlLevel pid_control_level,
                    const Vec4 & setpoint)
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

                printf("mode=%s pid_control=%s thr=%f rol=%3.3f pit=%f yaw=%f\n",
                        mode_names[mode].c_str(),
                        control_names[pid_control_level].c_str(),
                        thrust(setpoint),
                        roll(setpoint),
                        pitch(setpoint),
                        yaw(setpoint));
            }

    }; // class Simulator

} // namespace hf
