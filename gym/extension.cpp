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

class Dynamics {

    public:

        double z;

        bool is_airborne;

        Dynamics(double z) : z(z) {}

        void setMotors(
                const float motor1, 
                const float motor2, 
                const float motor3, 
                const float motor4)
        {
            dynamics_ = hf::Dynamics::Update(
                    dynamics_,
                    {motor1, motor2, motor3, motor4},
                    kVehicleParams);
        }

    private:

        hf::Dynamics dynamics_;
};

PYBIND11_MODULE(gymcopter_ext, m) {

    m.doc() = "pybind11 gymcopter extension";

    py::class_<Dynamics>(m, "Dynamics")

        // Bind the constructor (matching argument types)
        .def(py::init<double>(), py::arg("z") = 0.0)

        // Bind methods
        .def("setMotors", &Dynamics::setMotors)

        // Bind public member variables directly
        .def_readonly("z", &Dynamics::z)
        .def_readonly("is_airborne", &Dynamics::is_airborne);
}
