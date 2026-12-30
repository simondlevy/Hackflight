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
#include <sim/dynamics.hpp>

namespace py = pybind11;

static constexpr auto kVehicleParams = hf::ApexQuad::kVehicleParams;

class GymCopterPlugin {

    public:

        double foo_;

        GymCopterPlugin(double foo) : foo_(foo) {}

        void step(
                const double motor1, 
                const double motor2, 
                const double motor3, 
                const double motor4)
        {
            (void)motor1;
            (void)motor2;
            (void)motor3;
            (void)motor4;

            /*
            simulator_ = hf::Simulator::Step(
                    simulator_,
                    mode,
                    setpoint,
                    effector_fun,
                    vehicle_params,
                    wind_speed,
                    pid_control_level);

            return hf::Simulator::GetPose(simulator_);*/
        }
 
    private:

        hf::Dynamics dynamics;

};

PYBIND11_MODULE(gymcopter_ext, m) {

    m.doc() = "pybind11 gymcopter plugin";

    py::class_<GymCopterPlugin>(m, "GymCopterPlugin")

        // Bind the constructor (matching argument types)
        .def(py::init<double>(), py::arg("foo") = 0.0)

        // Bind methods
        .def("step", &GymCopterPlugin::step)

        // Bind public member variables directly
        .def_readwrite("foo", &GymCopterPlugin::foo_);
}
