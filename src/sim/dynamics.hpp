/* 
 * Platform-independent support for multirotor dynamics
 * 
 * Based on https://doi.org/10.1109/ROBOT.2004.1302409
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

namespace hf {

    class Dynamics {

        private:

            static constexpr float kInertiaScale = 4.55e-3;
            static constexpr float kDragScaleYaw = 9.09e-8;
            static constexpr float kDragScaleWind = 1.00e-3;

        public:

            static constexpr float kDefaultFreq = 1e5;

            typedef struct {

                // Crucial values
                float vbat; // volts
                uint8_t n;  // number of motors
                float kv;   // motor RPMS per volt
                float m;    // mass [kg]
                float l;    // arm length [m]

                // Needed for display only
                float leg_height; // m

            } VehicleParams; 

            typedef struct {

                float g;   // gravitational constant [m/s/s]
                float rho; // air density [kg/m^3]

            } WorldParams; 

            static constexpr WorldParams kEarthParams = {9.807, 1.225};

            State state;

            bool airborne;

            Dynamics() = default;

            Dynamics(const Dynamics & other) = default;

            Dynamics(const State & state, const bool airborne)
                : state(state), airborne(airborne) {}

            static auto GetMotorThrust(
                    const VehicleParams & vparams,
                    const float motor) -> float
            {
                const auto rpm = motor * vparams.vbat * vparams.kv;
                const auto omega = rpm * 2 * M_PI / 60;
                return omega * omega;
            }

            static auto Update(
                    const Dynamics & dynamics,
                    const Vec4 & rawforces,
                    const VehicleParams & vehicle_params,
                    const Vec2& wind_speed={0,0},
                    const WorldParams & world_params=kEarthParams,
                    const float freq=kDefaultFreq) -> Dynamics
            {
                // Useful abbreviations
                const float dt = 1 / freq;
                const auto state = dynamics.state;
                const auto pose = state.pose;
                const auto dpose = state.dpose;
                const auto g = world_params.g;
                const auto rho = world_params.rho;
                const auto m = vehicle_params.m;
                const auto l = vehicle_params.l;

                printf("dt=%e\n", dt);

                // Solve for B (propeller thrust coefficient) using known
                // vehicle constants and assumption that vehicle hovers
                // at 50% throttle
                const auto b = m * g / (vehicle_params.n * rho *
                        GetMotorThrust(vehicle_params, 0.5));

                // Compute second temporal derivative of vehicle pose
                const auto ddpose = ComputePoseSecondDerivative(rawforces,
                        pose.rot, wind_speed, g, rho, b, m, l);

                // We're airborne once net dz^2/dt exceeds 0; no longer airborne
                // if vertical velocity is negative and altitude is no longer
                // positive
                const auto airborne =
                    ddpose.loc.z > 0 ? true :
                    dynamics.airborne  && dpose.loc.z < 0 && pose.loc.z <= 0 ?
                    false :
                    dynamics.airborne;

                // Compute new state : if airborne, integrate derivatives;
                // otherwise, use a "landed" state (just location and heading)
                const auto newstate = 
                    airborne ?
                    state + State(dpose, ddpose) * dt :
                    State(Pose(Vec3(pose.loc.x, pose.loc.y, 0),
                                Vec3(0, 0, pose.rot.z)), Pose());

                return {newstate, airborne};
            }

        private:

            // Equation 12: compute second temporal derivative of pose from
            // forces on vehicle, including wind speed
            static auto ComputePoseSecondDerivative(const Vec4 & rawforces,
                    const Vec3 & angles, const Vec2& wind_speed,
                    const float g, const float rho, const float b,
                    const float m, const float l) -> Pose
            {
                // Forces scaled by air density
                const auto forces = rawforces * rho;

                // Body inertia const I [kg*m^2] and drag factor const
                // d [T=d*omega^2] estimated from vehicle mass
                const auto I = m * kInertiaScale;
                const auto d = m * kDragScaleYaw;

                // Second derivative of location
                const auto ddloc = Vec3(

                        // Rotate scaled thrust into world coordinates
                        Rotation(angles) * (b * thrust(forces) / m) +

                        // Add wind forces and subtract gravity
                        Vec3(
                            WindSpeedToForce(wind_speed.x, rho),
                            WindSpeedToForce(wind_speed.y, rho),
                            -g));

                // Second derivative of rotation
                const auto ddrot = Vec3(
                        b * l / I * roll(forces),
                        b * l / I * pitch(forces),
                        -l / I * d * yaw(forces));

                return {ddloc, ddrot};
            }

            static auto Rotation(const Vec3 rot) -> Vec3
            {
                const auto phi = rot.x;
                const auto theta = rot.y;
                const auto psi = rot.z;
                const auto cnphi = cos(-phi);
                const auto stheta = sin(theta);
                const auto snphi = sin(-phi);
                const auto cpsi = cos(psi);
                const auto spsi = sin(psi);

                return {
                    cnphi*stheta*cpsi + snphi*spsi, 
                        cnphi*stheta*spsi - snphi*cpsi, 
                        cos(phi) * cos(theta)
                };
            }

            static auto WindSpeedToForce(const float ws_kph,
                    const float rho) -> float
            {
                const float ws_mps = ws_kph * 1000 / 3600;

                return 0.5 * rho * kDragScaleWind * ws_mps*ws_mps *
                    Num::Sign(ws_mps);
            }

    }; // class Dynamics

} // namespace hf
