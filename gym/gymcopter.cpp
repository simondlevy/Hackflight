#include <pybind11/pybind11.h>

int add(int i, int j) {
    return i + j;
}

namespace py = pybind11;

PYBIND11_MODULE(gymcopter_ext, m) {
    m.doc() = "pybind11 gymcopter plugin";
    m.def("add", &add, "A function that adds two numbers");
}
