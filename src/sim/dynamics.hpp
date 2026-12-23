#pragma once

/*
 * Standalone multirotor flight dynamics class for simulators
 *
 * Based on:
 *
 *   @inproceedings{DBLP:conf/icra/BouabdallahMS04,
 *     author    = {Samir Bouabdallah and Pierpaolo Murrieri and Roland
 *                  Siegwart},
 *     title     = {Design and Control of an Indoor Micro Quadrotor},
 *     booktitle = {Proceedings of the 2004 {IEEE} International Conference on
 *                  Robotics and Automation, {ICRA} 2004, April 26 - May 1,
 *                  2004, New Orleans, LA, {USA}},
 *     pages     = {4393--4398},
 *     year      = {2004},
 *     crossref  = {DBLP:conf/icra/2004},
 *     url       = {https://doi.org/10.1109/ROBOT.2004.1302409},
 *     doi       = {10.1109/ROBOT.2004.1302409},
 *     timestamp = {Sun, 04 Jun 2017 01:00:00 +0200},
 *     biburl    = {https://dblp.org/rec/bib/conf/icra/BouabdallahMS04},
 *     bibsource = {dblp computer science bibliography, https://dblp.org}
 *   }
 *
 *   Copyright (C) 2025 Simon D. Levy
 *
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, in version 3.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 *   GNU General Public License for more details.
 *
 *   You should have received a copy of the GNU General Public License
 *   along with this program. If not, see <http:--www.gnu.org/licenses/>.
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <datatypes.hpp>

namespace hf {

    class Dynamics {

        public:

            static constexpr float kRollPitchYawScale = 500;

            class Pose {

                public:

                    double x;       // positive forward
                    double y;       // positive rightward
                    double z;       // positive upward
                    double phi;     // positive roll right
                    double theta;   // positive nose down
                    double psi;     // positive nose right

                    Pose() = default;

                    Pose(const Pose & other) = default;

                    Pose(
                            const double x, 
                            const double y,
                            const double z, 
                            const double phi, 
                            const double theta,
                            const double psi) 
                        : x(x), y(y), z(z), phi(phi), theta(theta), psi(psi) {}
            };

            // From Eqn. (11) in Bouabdallah,  Murrieri, Siegwart (2004). 
            // We use ENU coordinates based on 
            // https://www.bitcraze.io/documentation/system/platform/
            //   cf2-coordinate-system
            // Position in meters, velocity in meters/second, angles in degrees,
            // angular velocity in degrees/second.
            class State {

                public:

                    double x;       // positive forward
                    double dx;      // positive forward
                    double y;       // positive rightward
                    double dy;      // positive rightward
                    double z;       // positive upward
                    double dz;      // positive upward
                    double phi;     // positive roll right
                    double dphi;    // positive roll right
                    double theta;   // positive nose down
                    double dtheta;  // positive nose down
                    double psi;     // positive nose right
                    double dpsi;    // positive nose right

                    State() = default;

                    State(const Pose & p) 
                        : x(p.x), dx(0), y(p.y), dy(0), z(p.z), dz(0),
                        phi(p.phi), dphi(0), theta(p.theta), dtheta(0),
                        psi(p.psi), dpsi(0) {}

                    State(
                            const double x, const double dx,
                            const double y, const double dy,
                            const double z, const double dz,
                            const double phi, const double dphi,
                            const double theta, const double dtheta,
                            const double psi, const double dpsi)
                        : x(x), dx(dx), y(y), dy(dy), z(z), dz(dz), phi(phi),
                        dphi(dphi), theta(theta), dtheta(dtheta),
                        psi(psi), dpsi(dpsi) {}
            };

            typedef struct {

                // Crucial values
                double vbat; // volts
                uint8_t n;   // number of motors
                double kv;   // motor RPMS per volt
                double m;    // mass [kg]
                double l;    // arm length [m]

                // Needed for display only
                double leg_height; // m

            } VehicleParams; 

            typedef struct {

                double g;   // gravitational constant [m/s/s]
                double rho; // air density [kg/m^3]

            } WorldParams; 

             typedef struct {

                 float north;
                 float east;

            } WindSpeeds; 

           typedef Axes (*EffectorFun)(const Axes & setpoint);

            Dynamics() = default;

            Dynamics& operator=(const Dynamics& other) = default;

            Dynamics(const Pose & pose)
                : state_(pose), airborne_(false) {}

            Dynamics(const State & state, const State & dstate,
                    const bool airborne)
                : state_(state), dstate_(dstate), airborne_(airborne) {}


            static auto Update(
                    const Dynamics & dyn,
                    const VehicleParams & vparams,
                    const WindSpeeds & wind_speeds,
                    const float dt,
                    const Axes & forces,
                    const WorldParams wparams = { 9.807, 1.225 }) -> Dynamics
            {
                // Useful abbreviations
                const auto m = vparams.m;
                const auto l = vparams.l;
                const auto rho = wparams.rho;
                const auto cphi = cos(dyn.state_.phi);
                const auto cnphi = cos(-dyn.state_.phi);
                const auto snphi = sin(-dyn.state_.phi);
                const auto ctheta = cos(dyn.state_.theta);
                const auto stheta = sin(dyn.state_.theta);
                const auto cpsi = cos(dyn.state_.psi);
                const auto spsi = sin(dyn.state_.psi);
                const auto s = dyn.state_;
                const auto ds = dyn.dstate_;

                // Estimate body inertia I [kg*m^2] and drag factor d
                // [T=d*omega^2] from vehicle mass
                const auto I = m * 4.55e-3;
                const auto d = m * 9.09e-8;

                // Solve for B (propeller thrust coefficient) using known
                // vehicle constants and assumption that vehicle hovers
                // at 50% throttle
                const auto b = m * wparams.g /
                    (vparams.n * rho * GetMotorThrust(vparams, 0.5));

                // Scale forces by air density
                const auto newforces = Axes::Scale(forces, rho);

                // Equation 6 from Bouabdallah et al 2004
                const double u1 = b * newforces.thrust;
                const double u2 = b * newforces.roll;
                const double u3 = b * newforces.pitch;
                const double u4 = d * newforces.yaw;

                // Equation 12 line 6 for dz/dt in inertial (earth) frame
                const auto ddz = -wparams.g + (cphi * ctheta) * u1 / m;

                // We're airborne once net dz/dt exceeds 0; no longer
                // if vertical velocity is negative and altitude is no longer
                // positive
                const auto airborne =
                    ddz > 0 ? true :
                    dyn.airborne_ && s.dz < 0 && s.z <= 0 ? false :
                    dyn.airborne_;

                // Compute state as first temporal integral of first temporal
                // derivative
                const auto newstate = State(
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

                const auto newdstate = !airborne ? State() :

                    // Equation 12: compute new temporaral first derivative of
                    // state from forces on vehicle
                    State(
                            s.dx,
                            (cnphi*stheta*cpsi + snphi*spsi) * u1/m ,
                            s.dy,
                            (cnphi*stheta*spsi - snphi*cpsi) * u1/m,
                            s.dz,
                            ddz,
                            s.dphi,
                            l / I * u2,
                            s.dtheta,
                            l / I * u3,
                            s.dpsi,
                            -l / I * u4);

                // Add in wind speeds
                const auto newstate_with_wind = State(
                    newstate.x,
                    newstate.dx + wind_speeds.north/1e6,
                    newstate.y,
                    newstate.dy - wind_speeds.east/1e6,
                    newstate.z,
                    newstate.dz,
                    newstate.phi,
                    newstate.dphi,
                    newstate.theta,
                    newstate.dtheta,
                    newstate.psi,
                    newstate.dpsi
                );

                // Just landed?
                return dyn.airborne_ && !airborne ?

                    // yes: reset dynamics, keeping current pose
                    Dynamics(Pose(s.x, s.y, s.z, s.phi, s.theta, s.psi)) :

                        // no: update dynamics as usual
                        Dynamics(newstate_with_wind, newdstate, airborne); 

            } // update

            static auto GetMotorThrust(
                    const VehicleParams & vparams,
                    const float motor) -> float
            {
                const auto rpm = motor * vparams.vbat * vparams.kv;
                const auto omega = rpm * 2 * M_PI / 60;
                return omega * omega;
            }

            static State GetState(const Dynamics & d)
            {
                return d.state_;
            }

        private:

            // Vehicle state (Equation 11)
            State state_;

            // Vehicle state first derivative (Equation 12)
            State dstate_;

            // Flag for whether we're airborne and can update dynamics
            bool airborne_;

            static auto constrain_psi(const double psi) -> float
            {
                const auto twopi = 2 * M_PI;
                return psi + (psi > twopi ? -twopi : psi < -twopi ? twopi : 0);
            }

    }; // class Dynamics

} // namespace hf
