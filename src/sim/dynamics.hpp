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

            // Vehicle state (Equation 11)
            VehicleState state_;

            Dynamics() = default;

            Dynamics& operator=(const Dynamics& other) = default;

            Dynamics(const float x, const float y, const float z,
                    const float phi, const float theta, const float psi)
                : state_(VehicleState(
                            x, 0, y, 0, z, 0, phi, 0, theta, 0, psi, 0)),
                airborne_(false) {}

            Dynamics(const VehicleState & state, const VehicleState & dstate,
                    const bool airborne)
                : state_(state), dstate_(dstate), airborne_(airborne) {}

            static auto Update(
                    const Dynamics & dyn,
                    const float b,
                    const float I,
                    const float d,
                    const float rho,
                    const float g,
                    const float m,
                    const float l,
                    const float dt,
                    const Axes & forces) -> Dynamics
            {
                // Useful abbreviations
                const auto s = dyn.state_;

                const auto airborne = IsAirborne(s, forces, g, b, m, rho,
                        dyn.airborne_);

                const auto ds = dyn.dstate_;

                // Compute state as first temporal integral of first temporal
                // derivative
                const auto newstate = GetNewState(s, ds, dt, airborne);

                // Scale forces by air density
                const auto newforces = Axes::Scale(forces, rho);

                const auto newdstate = !airborne ? VehicleState() :
                    GetNewStateDerivative(s, newforces, g, b, I, d, m, l);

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

            } // update

        private:

            // Vehicle state first derivative (Equation 12)
            VehicleState dstate_;

            // Flag for whether we're airborne and can update dynamics
            bool airborne_;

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

            static auto constrain_psi(const float psi) -> float
            {
                const auto twopi = 2 * M_PI;
                return psi + (psi > twopi ? -twopi : psi < -twopi ? twopi : 0);
            }

    }; // class Dynamics

} // namespace hf
