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

        float x, y, z, phi, theta, psi;
        
        PySimulator(const float x, const float y, const float z)
            : x(x), y(y), z(z), phi(0), theta(0), psi(0),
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

            const auto pose = hf::Simulator::GetPose(cpp_simulator_);

            x = pose.loc.x;
            y = pose.loc.y;
            z = pose.loc.z;
            phi = pose.rot.x;
            theta = pose.rot.y;
            psi = pose.rot.z;
        }

    private:

        hf::Simulator cpp_simulator_;

};

PYBIND11_MODULE(gymcopter_ext, m) {

    m.doc() = "pybind11 gymcopter extension";

    py::class_<PySimulator>(m, "PySimulator")

        // Bind the constructor (matching argument types)
        .def(py::init<const float, const float, const float>(),
                py::arg("x"), py::arg("y"), py::arg("z"))

        // Bind methods
        .def("step", &PySimulator::step)

        // Bind public member variables directly
        .def_readonly("x", &PySimulator::x)
        .def_readonly("y", &PySimulator::y)
        .def_readonly("z", &PySimulator::z)
        .def_readonly("phi", &PySimulator::z)
        .def_readonly("theta", &PySimulator::z)
        .def_readonly("psi", &PySimulator::z);
}
