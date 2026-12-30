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

#include <sim/simulator.hpp>

namespace py = pybind11;

int add(int i, int j) {
    return i + j;
}

namespace py = pybind11;

class GymCopterPlugin {

    public:

        GymCopterPlugin(
                const std::string &name, double x = 0.0) : name(name), x(x) {}

        void move(double dx) { x += dx; }

        double get_x() const { return x; }

        std::string name;

    private:
        double x;
};

PYBIND11_MODULE(gymcopter_ext, m) {

    m.doc() = "pybind11 gymcopter plugin";

    m.def("add", &add, "A function that adds two numbers");

    py::class_<GymCopterPlugin>(m, "GymCopterPlugin")

        // Bind the constructor (matching argument types)
        .def(py::init<const std::string &, double>(),
                py::arg("name"), py::arg("x") = 0.0)

        // Bind methods
        .def("move", &GymCopterPlugin::move)
        .def("get_x", &GymCopterPlugin::get_x)

        // Bind public member variables directly
        .def_readwrite("name", &GymCopterPlugin::name);
}
