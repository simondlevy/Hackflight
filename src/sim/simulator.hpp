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
            {
                //airborne_ = false;

                //state_ = {x, 0, y, 0, z, 0, phi, 0, theta, 0, psi, 0};

                dynamics_ = Dynamics(x, y, z, phi, theta, psi);

                pid_controller_ = PidController();
            }

        private:

            // Vehicle dynamics based on
            // https://doi.org/10.1109/ROBOT.2004.1302409
            class Dynamics {

                public:

                    Dynamics() = default;

                    Dynamics(const float x, const float y, const float z,
                            const float phi, const float theta, const float psi)
                        : state_(x, 0, y, 0, z, 0, phi, 0, theta, 0, psi, 0),
                        dstate_({}),
                        airborne_(false) {}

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

                        const auto oldstate = dynamics.state_;

                        const auto newairborne = IsAirborne(oldstate,
                                dynamics.airborne_, forces, g, b, m, rho);

                        const auto newstate =
                            GetNewState(dynamics, dt, newairborne);

                        const auto newdstate = !newairborne ? VehicleState() :
                            GetNewStateDerivative(dynamics,
                                    Axes::Scale(forces, rho),
                                    g, b, I, d, m, l);

                        const auto just_landed =
                            dynamics.airborne_ && !newairborne;

                        const auto state =
                            just_landed ? 
                            VehicleState(oldstate.x, 0, oldstate.y, 0,
                                    oldstate.z, 0, oldstate.phi, 0,
                                    oldstate.theta, 0, oldstate.psi, 0) :
                            newstate;

                        const auto dstate = just_landed ?  VehicleState() : newdstate;

                        const auto airborne = just_landed ? false : newairborne;

                        return Dynamics(state, dstate, airborne);
                    }

                    static auto GetState(const Dynamics & dynamics) -> VehicleState
                    {
                        return dynamics.state_;
                    }

                private:

                    // Vehicle state (Equation 11)
                    VehicleState state_;

                    // Vehicle state first derivative (Equation 12)
                    VehicleState dstate_;

                    // Flag for whether we're airborne and can update dynamics
                    bool airborne_;

                    Dynamics(
                            const VehicleState & state, 
                            const VehicleState & dstate, 
                            const bool airborne)
                        : state_(state),
                        dstate_(dstate),
                        airborne_(airborne) {}

                    // Compute state as first temporal integral of first temporal
                    // derivative
                    static auto GetNewState(
                            const Dynamics & dynamics,
                            const float dt, 
                            const bool airborne) -> VehicleState
                    {
                        const auto s = dynamics.state_;
                        const auto ds = dynamics.dstate_;

                        return VehicleState(
                                s.x + (airborne ? dt * ds.x : 0),
                                s.dx + (airborne ? dt * ds.dx : 0),
                                s.y + (airborne ? dt * ds.y : 0),
                                s.dy + (airborne ? dt * ds.dy : 0),
                                s.z + (airborne ? dt * ds.z : 0),
                                s.dz + (airborne ? dt * ds.dz : 0),
                                s.phi + (airborne ? dt * ds.phi : 0),
                                s.dphi + (airborne ? dt * ds.dphi : 0),
                                s.theta + (airborne ? dt * ds.theta : 0),
                                s.dtheta + (airborne ? dt * ds.dtheta : 0),
                                constrain_psi(s.psi + (airborne ? dt * ds.psi : 0)),
                                s.dpsi + (airborne ? dt * ds.dpsi : 0));
                    }

                    // Equation 12: compute new temporaral first derivative of
                    // state from forces on vehicle
                    static auto GetNewStateDerivative(
                            const Dynamics & dynamics,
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

                        const auto s = dynamics.state_;

                        const auto cnphi = cos(-s.phi);
                        const auto stheta = sin(s.theta);
                        const auto snphi = sin(-s.phi);
                        const auto cpsi = cos(s.psi);
                        const auto spsi = sin(s.psi);

                        return VehicleState(
                                s.dx,
                                (cnphi*stheta*cpsi + snphi*spsi) * u1/m ,
                                s.dy,
                                (cnphi*stheta*spsi - snphi*cpsi) * u1/m,
                                s.dz,
                                -g + (cos(s.phi) * cos(s.theta)) * b *
                                newforces.thrust / m,
                                s.dphi,
                                l / I * u2,
                                s.dtheta,
                                l / I * u3,
                                s.dpsi,
                                -l / I * u4);
                    }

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
                        const auto newforces = Axes::Scale(forces, rho);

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

            };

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
                (void)wind_speed;  // XXX

                auto pid_controller = sim.pid_controller_;

                // The following loop will update these
                //auto state = sim.state_;
                //auto dstate = sim.dstate_;
                //auto airborne = sim.airborne_;
                auto dynamics = sim.dynamics_;

                // Run slow PID control in outer loop -------------------------
                for (uint32_t i=0; i<kPidSlowFreq/framerate; ++i) {

                    // Add windspeed
                    //const auto wstate = AddWindSpeed(state, wind_speed);

                    // Run fast PID control and mixer in middle loop ----------
                    for (uint32_t j=0; j<kPidFastFreq/kPidSlowFreq; ++j) {

                        // Run PID control to get new setpoint
                        pid_controller = PidController::Run(
                                pid_controller, mode>kModeArmed, // airborne?
                                1/(float)kPidFastFreq, // dt
                                //mode, RadiansToDegrees(state),
                                mode, RadiansToDegrees(GetState(sim)),
                                cmd_setpoint, pid_control_level);

                        const auto pid_setpoint =
                            PidController::GetSetpoint(pid_controller);

                        //Report(mode, pid_control_level, pid_setpoint);

                        // Run PID-control output through vehicle effector
                        // dynamics to get thrust, roll, pitch, yaw forces
                        const auto forces = effector_fun(pid_setpoint);

                        // Run dynamics in inner loop -------------------------
                        for (uint32_t k=0; k<kDynamicsFreq/kPidFastFreq; ++k) {

                            dynamics = Dynamics::Update(dynamics, forces,
                                    vehicle_params, world_params,
                                    1 / kDynamicsFreq); // dt

                            /*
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

                            const auto newairborne = IsAirborne(state, forces,
                                    g, b, m, rho, airborne);

                            const auto dt = 1 / kDynamicsFreq;

                            const auto newstate =
                                GetNewState(state, dstate, dt, newairborne);

                            const auto newdstate = !newairborne ? VehicleState() :
                                GetNewStateDerivative(state,
                                        Axes::Scale(forces, rho),
                                        g, b, I, d, m, l);

                            const auto just_landed = airborne && !newairborne;

                            state =
                                just_landed ? 
                                VehicleState(state.x, 0, state.y, 0, state.z,
                                        0, state.phi, 0, state.theta, 0,
                                        state.psi, 0) :
                                newstate;

                            dstate = just_landed ?  VehicleState() : newdstate;

                            airborne = just_landed ? false : newairborne;*/
                        }
                    }
                }

                // return Simulator(state, dstate, airborne, dynamics, pid_controller);
                return Simulator(dynamics, pid_controller);
            }

            static auto GetState(const Simulator & sim) -> VehicleState
            {
                // return sim.state_;
                return Dynamics::GetState(sim.dynamics_);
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

            /*
            // Vehicle state (Equation 11)
            VehicleState state_;

            // Vehicle state first derivative (Equation 12)
            VehicleState dstate_;

            // Flag for whether we're airborne and can update dynamics
            bool airborne_;
            */

            Dynamics dynamics_;

            PidController pid_controller_;

            Simulator(
                    const Dynamics & dynamics,
                    const PidController & pid_controller)
                : dynamics_(dynamics), pid_controller_(pid_controller) {}

            /*
            Simulator(
                    const VehicleState & state,
                    const VehicleState & dstate,
                    const bool airborne,
                    const Dynamics & dynamics,
                    const PidController & pid_controller)
                : state_(state),
                dstate_(dstate),
                airborne_(airborne),
                dynamics_(dynamics),
                pid_controller_(pid_controller) {}*/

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
                const auto newforces = Axes::Scale(forces, rho);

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

            // Compute state as first temporal integral of first temporal
            // derivative
            static auto GetNewState(
                    const VehicleState &s,
                    const VehicleState &ds,
                    const float dt, 
                    const bool airborne) -> VehicleState
            {
                return VehicleState(
                        s.x + (airborne ? dt * ds.x : 0),
                        s.dx + (airborne ? dt * ds.dx : 0),
                        s.y + (airborne ? dt * ds.y : 0),
                        s.dy + (airborne ? dt * ds.dy : 0),
                        s.z + (airborne ? dt * ds.z : 0),
                        s.dz + (airborne ? dt * ds.dz : 0),
                        s.phi + (airborne ? dt * ds.phi : 0),
                        s.dphi + (airborne ? dt * ds.dphi : 0),
                        s.theta + (airborne ? dt * ds.theta : 0),
                        s.dtheta + (airborne ? dt * ds.dtheta : 0),
                        constrain_psi(s.psi + (airborne ? dt * ds.psi : 0)),
                        s.dpsi + (airborne ? dt * ds.dpsi : 0));
            }

            // Equation 12: compute new temporaral first derivative of
            // state from forces on vehicle
            static auto GetNewStateDerivative(
                    const VehicleState & s,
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

                const auto cnphi = cos(-s.phi);
                const auto stheta = sin(s.theta);
                const auto snphi = sin(-s.phi);
                const auto cpsi = cos(s.psi);
                const auto spsi = sin(s.psi);

                return VehicleState(
                        s.dx,
                        (cnphi*stheta*cpsi + snphi*spsi) * u1/m ,
                        s.dy,
                        (cnphi*stheta*spsi - snphi*cpsi) * u1/m,
                        s.dz,
                        -g + (cos(s.phi) * cos(s.theta)) * b *
                        newforces.thrust / m,
                        s.dphi,
                        l / I * u2,
                        s.dtheta,
                        l / I * u3,
                        s.dpsi,
                        -l / I * u4);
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

            static auto constrain_psi(const float psi) -> float
            {
                const auto twopi = 2 * M_PI;
                return psi + (psi > twopi ? -twopi : psi < -twopi ? twopi : 0);
            }


            static auto KphToMps(const float kph) -> float
            {
                return kph * 1000 / 3600;
            }
    };
}
