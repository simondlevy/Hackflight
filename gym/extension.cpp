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
        
        int fps;
        float z;

        PySimulator(const int fps, const float z)
            : fps(fps), z(z), // true = start off airborne
            cpp_simulator_(hf::Simulator(hf::Pose({0, 0, z}, {}), true)) {}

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

            printf("Z=%f\n", pose.loc.z);
        }

    private:

        hf::Simulator cpp_simulator_;
};

PYBIND11_MODULE(gymcopter_ext, m) {

    m.doc() = "pybind11 gymcopter extension";

    py::class_<PySimulator>(m, "PySimulator")

        // Bind the constructor (matching argument types)
        .def(py::init<int, float>(), py::arg("fps"), py::arg("z"))

        // Bind methods
        .def("step", &PySimulator::step)

        // Bind public member variables directly
        .def_readonly("z", &PySimulator::z);
}
