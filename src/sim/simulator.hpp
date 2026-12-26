/* 
 * Platform-independent support for fast simulator loop (PID control and
 * dynamics)
 * 
 * Vehicle dynamics based on https://doi.org/10.1109/ROBOT.2004.1302409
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

namespace hf {

    class Simulator {

        private:

            static constexpr float kDynamicsFreq = 1e5; // Hz
            static constexpr float kPidFastFreq = 500; // 1024 Plank 
            static constexpr float kPidSlowFreq = 100;

        public:

            typedef struct {

                // Crucial values
                float vbat; // volts
                uint8_t n;   // number of motors
                float kv;   // motor RPMS per volt
                float m;    // mass [kg]
                float l;    // arm length [m]

                // Needed for display only
                float leg_height; // m

            } VehicleParams; 

            typedef struct {

                float north;
                float east;

            } WindSpeed; 

            typedef struct {

                float g;   // gravitational constant [m/s/s]
                float rho; // air density [kg/m^3]

            } WorldParams; 

            typedef Axes (*EffectorFun)(const Axes & setpoint);

            Simulator() = default;

            Simulator(const float x, const float y, const float z,
                    const float phi, const float theta, const float psi)
                : dynamics_(x, y, z, phi, theta, psi),
                pid_controller_(PidController()) {}

        private:

            // Vehicle dynamics based on
            // https://doi.org/10.1109/ROBOT.2004.1302409
            class Dynamics {

                public:

                    // Vehicle state (Equation 11)
                    VehicleState state;

                    // Vehicle state first derivative (Equation 12)
                    VehicleState dstate;

                    // Flag for whether we're airborne and can update dynamics
                    bool airborne;

                    Dynamics() = default;

                    Dynamics(const float x, const float y, const float z,
                            const float phi, const float theta, const float psi)
                        : state(x, y, z, phi, theta, psi),
                        dstate({}),
                        airborne(false) {}

                    Dynamics(const VehicleState & state,
                            const VehicleState & dstate, const bool airborne)
                        : state(state), dstate(dstate), airborne(airborne) {}

                    static auto Update(
                            const Dynamics & dynamics,
                            const Axes & forces,
                            const VehicleParams & vehicle_params,
                            const WorldParams & world_params,
                            const float dt
                            ) -> Dynamics
                    {
                        // Useful abbreviations
                        const auto g = world_params.g;
                        const auto rho = world_params.rho;
                        const auto m = vehicle_params.m;
                        const auto l = vehicle_params.l;

                        // Solve for B (propeller thrust coefficient) using known
                        // vehicle constants and assumption that vehicle hovers
                        // at 50% throttle
                        const auto b = m * g / (vehicle_params.n * rho *
                                GetMotorThrust(vehicle_params, 0.5));

                        // Estimate body inertia I [kg*m^2] and drag factor d
                        // [T=d*omega^2] from vehicle mass
                        const auto I = m * 4.55e-3;
                        const auto d = m * 9.09e-8;

                        const auto oldstate = dynamics.state;

                        const auto airborne = IsAirborne(oldstate,
                                dynamics.airborne, forces, g, b, m, rho);

                        // Compute state as first temporal integral of first temporal
                        // derivative
                        const auto state =
                            airborne ?
                            dynamics.state + dynamics.dstate * dt :
                            dynamics.state;

                        // Equation 12: compute new temporaral first derivative of
                        // state from forces on vehicle
                        const auto dstate = 
                            airborne ?
                            GetNewStateDerivative(dynamics.state, forces * rho,
                                    g, b, I, d, m, l) :
                            VehicleState();

                        const auto just_landed =
                            dynamics.airborne && !airborne;

                        const auto newstate =
                            just_landed ? 
                            VehicleState(oldstate.x, oldstate.y,
                                    oldstate.z, oldstate.phi, 
                                    oldstate.theta, oldstate.psi) :
                            state;

                        const auto newdstate = just_landed ?  VehicleState() : dstate;

                        const auto newairborne = just_landed ? false : airborne;

                        return Dynamics(newstate, newdstate, newairborne);
                    }


                private:

                   static auto IsAirborne(
                            const VehicleState & state,
                            const bool airborne,
                            const Axes & forces,
                            const float g,
                            const float b,
                            const float m,
                            const float rho) -> bool
                    {
                        // Scale forces by air density
                        const auto newforces = forces * rho;

                        // Equation 12 line 6 for dz/dt in inertial (earth) frame
                        const auto ddz = -g + (cos(state.phi) * cos(state.theta)) *
                            b * newforces.thrust / m;

                        // We're airborne once net dz/dt exceeds 0; no longer
                        // if vertical velocity is negative and altitude is no longer
                        // positive
                        return ddz > 0 ? true :
                            airborne && state.dz < 0 && state.z <= 0 ? false :
                            airborne;
                    }

            }; // class Dynamics

        public:

            static auto Step(
                    const Simulator & sim,
                    const Mode mode,
                    const Axes & cmd_setpoint,
                    EffectorFun effector_fun,
                    const VehicleParams & vehicle_params,
                    const WindSpeed & wind_speed,
                    const PidController::ControlLevel pid_control_level,
                    const WorldParams world_params = { 9.807, 1.225 },
                    const float framerate=32) -> Simulator 
            {
                (void)wind_speed; // XXX

                // The loops below will update these
                auto pid_controller = sim.pid_controller_;
                auto dynamics = sim.dynamics_;

                // Run slow PID control in outer loop -------------------------
                for (uint32_t i=0; i<kPidSlowFreq/framerate; ++i) {

                    // Run fast PID control and mixer in middle loop ----------
                    for (uint32_t j=0; j<kPidFastFreq/kPidSlowFreq; ++j) {

                        // Run PID control to get new setpoint
                        pid_controller = PidController::Run(
                                pid_controller, mode>kModeArmed, // airborne?
                                1/(float)kPidFastFreq, // dt
                                mode, RadiansToDegrees(sim.dynamics_.state),
                                cmd_setpoint, pid_control_level);

                        const auto pid_setpoint =
                            PidController::GetSetpoint(pid_controller);

                        //Report(mode, pid_control_level, pid_setpoint);

                        // Run PID-control output through vehicle effector
                        // dynamics to get thrust, roll, pitch, yaw forces
                        const auto forces = effector_fun(pid_setpoint);

                        // Run dynamics in inner loop -------------------------
                        for (uint32_t k=0; k<kDynamicsFreq/kPidFastFreq; ++k) {

                            dynamics = UpdateDynamics(dynamics, forces,
                                    vehicle_params, world_params,
                                    1 / kDynamicsFreq); // dt
                        }
                    }
                }

                // return Simulator(state, dstate, airborne, dynamics, pid_controller);
                return Simulator(dynamics, pid_controller);
            }

            static auto GetState(const Simulator & sim) -> VehicleState
            {
                return sim.dynamics_.state;
            }

            static auto GetPidSetpoint(const Simulator & sim)
            {
                return PidController::GetSetpoint(sim.pid_controller_);
            }

            static auto GetMotorThrust(
                    const VehicleParams & vparams,
                    const float motor) -> float
            {
                const auto rpm = motor * vparams.vbat * vparams.kv;
                const auto omega = rpm * 2 * M_PI / 60;
                return omega * omega;
            }

        private:

            Dynamics dynamics_;

            PidController pid_controller_;

            Simulator(
                    const Dynamics & dynamics,
                    const PidController & pid_controller)
                : dynamics_(dynamics), pid_controller_(pid_controller) {}

            static void Report(
                    const Mode mode,
                    const PidController::ControlLevel pid_control_level,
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

                printf("mode=%s pid_control=%s thrust=%3.3f\n",
                        mode_names[mode].c_str(),
                        control_names[pid_control_level].c_str(),
                        setpoint.thrust);
            }

            static auto GetNewStateDerivative(
                    const VehicleState & state,
                    const Axes & newforces,
                    const float g,
                    const float b,
                    const float I,
                    const float d,
                    const float m,
                    const float l) -> VehicleState
            {
                // Equation 6 from Bouabdallah et al 2004
                const auto u1 = b * newforces.thrust;
                const auto u2 = b * newforces.roll;
                const auto u3 = b * newforces.pitch;
                const auto u4 = d * newforces.yaw;

                const auto cnphi = cos(-state.phi);
                const auto stheta = sin(state.theta);
                const auto snphi = sin(-state.phi);
                const auto cpsi = cos(state.psi);
                const auto spsi = sin(state.psi);

                return VehicleState(
                        state.dx,
                        (cnphi*stheta*cpsi + snphi*spsi) * u1/m ,
                        state.dy,
                        (cnphi*stheta*spsi - snphi*cpsi) * u1/m,
                        state.dz,
                        -g + (cos(state.phi) * cos(state.theta)) * b *
                        newforces.thrust / m,
                        state.dphi,
                        l / I * u2,
                        state.dtheta,
                        l / I * u3,
                        state.dpsi,
                        -l / I * u4);
            }


            static auto RadiansToDegrees(VehicleState state) -> VehicleState
            {
                return VehicleState(state.x, state.dx, state.y, state.dy,
                        state.z, state.dz,
                        Num::kRad2Deg * state.phi,
                        Num::kRad2Deg * state.dphi,
                        Num::kRad2Deg * state.theta,
                        Num::kRad2Deg * state.dtheta,
                        Num::kRad2Deg * state.psi,
                        Num::kRad2Deg * state.dpsi);
            }

            static auto UpdateDynamics(
                    const Dynamics & dynamics,
                    const Axes & forces,
                    const VehicleParams & vehicle_params,
                    const WorldParams & world_params,
                    const float dt
                    ) -> Dynamics
            {
                // Useful abbreviations
                const auto g = world_params.g;
                const auto rho = world_params.rho;
                const auto m = vehicle_params.m;
                const auto l = vehicle_params.l;

                // Solve for B (propeller thrust coefficient) using known
                // vehicle constants and assumption that vehicle hovers
                // at 50% throttle
                const auto b = m * g / (vehicle_params.n * rho *
                        GetMotorThrust(vehicle_params, 0.5));

                // Estimate body inertia I [kg*m^2] and drag factor d
                // [T=d*omega^2] from vehicle mass
                const auto I = m * 4.55e-3;
                const auto d = m * 9.09e-8;

                const auto oldstate = dynamics.state;

                const auto airborne = IsAirborne( oldstate, forces, g, b, m,
                        rho, dynamics.airborne);

                // Compute state as first temporal integral of first temporal
                // derivative
                const auto state =
                    airborne ?
                    dynamics.state + dynamics.dstate * dt :
                    dynamics.state;

                // Equation 12: compute new temporaral first derivative of
                // state from forces on vehicle
                const auto dstate = 
                    airborne ?
                    GetNewStateDerivative(dynamics.state, forces * rho,
                            g, b, I, d, m, l) :
                    VehicleState();

                const auto just_landed =
                    dynamics.airborne && !airborne;

                const auto newstate =
                    just_landed ? 
                    VehicleState(oldstate.x, oldstate.y,
                            oldstate.z, oldstate.phi, 
                            oldstate.theta, oldstate.psi) :
                    state;

                const auto newdstate = just_landed ?  VehicleState() : dstate;

                const auto newairborne = just_landed ? false : airborne;

                return Dynamics(newstate, newdstate, newairborne);
            }

            static auto IsAirborne(
                    const VehicleState & s,
                    const Axes & forces,
                    const float g,
                    const float b,
                    const float m,
                    const float rho,
                    const bool airborne) -> bool
            {
                // Scale forces by air density
                const auto newforces = forces * rho;

                // Equation 12 line 6 for dz/dt in inertial (earth) frame
                const auto ddz = -g + (cos(s.phi) * cos(s.theta)) *
                    b * newforces.thrust / m;

                // We're airborne once net dz/dt exceeds 0; no longer
                // if vertical velocity is negative and altitude is no longer
                // positive
                return ddz > 0 ? true :
                    airborne && s.dz < 0 && s.z <= 0 ? false :
                    airborne;
            }

            static auto constrain_psi(const float psi) -> float
            {
                const auto twopi = 2 * M_PI;
                return psi + (psi > twopi ? -twopi : psi < -twopi ? twopi : 0);
            }


            static auto KphToMps(const float kph) -> float
            {
                return kph * 1000 / 3600;
            }

    }; // class Simulator

} // namespace hf
