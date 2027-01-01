/* 
 * Python extension for gym-copter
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

#include <pybind11/pybind11.h>

#include <sim/vehicles/quadx/apexquad.hpp>
#include <sim/simulator.hpp>

namespace py = pybind11;

class PySimulator {

    public:

        float dt, x, dx, y, dy, z, dz, phi, dphi, theta, dtheta, psi, dpsi;
        
        PySimulator(const float x=0, const float y=0, const float z=0,
                const float phi=0, const float theta=0, const float psi=0)
            : dt(hf::Simulator::GetDt()),
            x(x), dx(0), y(y), dy(0), z(z), dz(0),
            phi(phi), dphi(0), theta(theta), dtheta(0), psi(psi), dpsi(0),
            cpp_simulator_( // true = start off airborne
                    hf::Simulator(hf::Pose({x, y, z}, {}), true)) {}

        void step(const float throttle, const float roll,
                const float pitch, const float yaw)
        {
            cpp_simulator_ = hf::Simulator::Step(
                    cpp_simulator_,
                    hf::kModeArmed,
                    {throttle, roll, pitch, yaw},
                    hf::ApexQuad::Run,
                    hf::ApexQuad::kVehicleParams,
                    hf::PidController::kControlStabilize);

            const auto state = hf::Simulator::GetState(cpp_simulator_);

            x = state.pose.loc.x;
            dx = state.dpose.loc.x;
            y = state.pose.loc.y;
            dy = state.dpose.loc.y;
            z = state.pose.loc.z;
            dz = state.dpose.loc.z;
            phi = state.pose.rot.x;
            dphi = state.dpose.rot.x;
            theta = state.pose.rot.y;
            dtheta = state.dpose.rot.y;
            psi = state.pose.rot.z;
            dpsi = state.dpose.rot.z;
        }

    private:

        hf::Simulator cpp_simulator_;

};

PYBIND11_MODULE(gymcopter_ext, m) {

    m.doc() = "pybind11 gymcopter extension";

    py::class_<PySimulator>(m, "PySimulator")

        // Bind the constructor (matching argument types)
        .def(py::init<
                const float, const float, const float,
                const float, const float, const float>(),
                py::arg("x")=0,
                py::arg("y")=0,
                py::arg("z")=0,
                py::arg("phi")=0,
                py::arg("theta")=0,
                py::arg("psi")=0)

        // Bind methods
        .def("step", &PySimulator::step)

        // Bind public member variables directly
        .def_readonly("dt", &PySimulator::dt)
        .def_readonly("x", &PySimulator::x)
        .def_readonly("dx", &PySimulator::dx)
        .def_readonly("y", &PySimulator::y)
        .def_readonly("dy", &PySimulator::dy)
        .def_readonly("z", &PySimulator::z)
        .def_readonly("dz", &PySimulator::dz)
        .def_readonly("phi", &PySimulator::phi)
        .def_readonly("dphi", &PySimulator::dphi)
        .def_readonly("theta", &PySimulator::theta)
        .def_readonly("dtheta", &PySimulator::dtheta)
        .def_readonly("psi", &PySimulator::psi)
        .def_readonly("dpsi", &PySimulator::dpsi);
}
