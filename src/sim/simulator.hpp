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
                : dynamics_(Dynamics(x, y, z, phi, theta, psi)),
                state_(x, 0, y, 0, z, 0, phi, 0, theta, 0, psi, 0),
                pid_controller_(PidController()) {}

            Simulator(const Dynamics & dynamics,
                    const PidController & pid_controller)
                : dynamics_(dynamics), pid_controller_(pid_controller) {}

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

                const auto dt = 1/(float)kPidFastFreq;

                auto pid_controller = sim.pid_controller_;

                auto dynamics = sim.dynamics_;

                // Solve for B (propeller thrust coefficient) using known
                // vehicle constants and assumption that vehicle hovers
                // at 50% throttle
                const auto b = vehicle_params.m * world_params.g /
                    (vehicle_params.n * world_params.rho *
                     GetMotorThrust(vehicle_params, 0.5));

                // Estimate body inertia I [kg*m^2] and drag factor d
                // [T=d*omega^2] from vehicle mass
                const auto I = vehicle_params.m * 4.55e-3;
                const auto d = vehicle_params.m * 9.09e-8;

                // Run slow PID control in outer loop -------------------------
                for (uint32_t i=0; i<kPidSlowFreq/framerate; ++i) {

                    // Convert state values from radians to degrees for PID
                    // controllers
                    const auto state = RadiansToDegrees(dynamics.state_);

                    // Add windspeed
                    //const auto wstate = AddWindSpeed(state, wind_speed);

                    // Run fast PID control and mixer in middle loop ----------
                    for (uint32_t j=0; j<kPidFastFreq/kPidSlowFreq; ++j) {

                        // Run PID control to get new setpoint
                        pid_controller = PidController::Run(
                                pid_controller,
                                mode>kModeArmed, // airborne?
                                dt,
                                mode,
                                state,
                                cmd_setpoint,
                                pid_control_level);

                        const auto pid_setpoint =
                            PidController::GetSetpoint(pid_controller);

                        //Report(mode, pid_control_level, pid_setpoint);

                        // Run PID-control output through vehicle effector
                        // dynamics to get thrust, roll, pitch, yaw forces
                        const auto forces = effector_fun(pid_setpoint);

                        // Run dynamics in inner loop -------------------------
                        for (uint32_t k=0; k<kDynamicsFreq/kPidFastFreq; ++k) {

                            const auto s = dynamics.state_;

                            const auto g = world_params.g;
                            const auto rho = world_params.rho;
                            const auto m = vehicle_params.m;
                            const auto l = vehicle_params.l;

                            const auto airborne = IsAirborne( s, forces, g, b,
                                    m, rho, dynamics.airborne_);

                            const auto ds = dynamics.dstate_;

                            const auto dt = 1 / kDynamicsFreq;

                            const auto newstate = GetNewState(s, ds, dt, airborne);

                            const auto newdstate = !airborne ? VehicleState() :
                                GetNewStateDerivative(s,
                                        Axes::Scale(forces, rho),
                                        g, b, I, d, m, l);

                            const auto just_landed =
                                dynamics.airborne_ && !airborne;

                            dynamics = Dynamics::Update(s, newstate,
                                    newdstate, airborne, just_landed);
                        }
                    }
                }

                return Simulator(dynamics, pid_controller);
            }

            static auto GetState(const Simulator & sim)
            {
                return sim.dynamics_.state_;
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

            VehicleState state_;

            // Vehicle state first derivative (Equation 12)
            VehicleState dstate_;

            // Flag for whether we're airborne and can update dynamics
            bool airborne_;

            PidController pid_controller_;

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

#if 0
            // Based on https://doi.org/10.1109/ROBOT.2004.1302409
            static auto UpdateDynamics(
                    const Simulator & sim,
                    const VehicleParams & vparams,
                    const float dt,
                    const Axes & forces,
                    const WorldParams wparams = { 9.807, 1.225 }) // -> Dynamics
            {
                // Useful abbreviations
                const auto m = vparams.m;
                const auto l = vparams.l;
                const auto rho = wparams.rho;
                const auto s = sim.state_;
                const auto cphi = cos(s.phi);
                const auto cnphi = cos(-s.phi);
                const auto snphi = sin(-s.phi);
                const auto ctheta = cos(s.theta);
                const auto stheta = sin(s.theta);
                const auto cpsi = cos(s.psi);
                const auto spsi = sin(s.psi);
                const auto ds = sim.dstate_;

                // Scale forces by air density
                const auto newforces = Axes::Scale(forces, rho);

                // Equation 12 line 6 for dz/dt in inertial (earth) frame
                const auto ddz = -wparams.g + (cphi * ctheta) * b *
                    newforces.thrust / m;

                // We're airborne once net dz/dt exceeds 0; no longer
                // if vertical velocity is negative and altitude is no longer
                // positive
                const auto airborne =
                    ddz > 0 ? true :
                    sim.airborne_ && s.dz < 0 && s.z <= 0 ? false :
                    sim.airborne_;

                // Compute state as first temporal integral of first temporal
                // derivative
                const auto newstate = VehicleState(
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

                /*
                // Estimate body inertia I [kg*m^2] and drag factor d
                // [T=d*omega^2] from vehicle mass
                const auto I = m * 4.55e-3;
                const auto d = m * 9.09e-8;

                const auto u1 = b * newforces.thrust;

                const auto newdstate = !airborne ? VehicleState() :

                    // Equation 12: compute new temporaral first derivative of
                    // state from forces on vehicle
                    VehicleState(
                            s.dx,
                            (cnphi*stheta*cpsi + snphi*spsi) * u1/m ,
                            s.dy,
                            (cnphi*stheta*spsi - snphi*cpsi) * u1/m,
                            s.dz,
                           -wparams.g + (cphi * ctheta) * b *
                           newforces.thrust / m; ddz,
                            s.dphi,
                            l / I * b * newforces.roll,
                            s.dtheta,
                            l / I * b * newforces.pitch,
                            s.dpsi,
                            -l / I * d * newforces.yaw);
                            */

                /*
                // Just landed?
                return dyn.airborne_ && !airborne ?

                    // yes: reset dynamics, keeping current pose
                    Dynamics(
                            VehicleState(
                                s.x, 0, s.y, 0, s.z, 0,
                                s.phi, 0, s.theta, 0, s.psi, 0),
                            VehicleState(),
                            false) :

                        // no: update dynamics as usual
                        Dynamics(newstate, newdstate, airborne); 
                        */

            }
#endif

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
