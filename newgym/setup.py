from setuptools import setup
from pybind11.setup_helpers import Pybind11Extension, build_ext

ext_modules = [
    Pybind11Extension(
        "gymcopter",                # Name of the module imported in Python
        ["gymcopter.cpp"],          # List of C++ source files
        cxx_std=17,               # C++ standard (11, 14, 17, or 20)
    ),
]

setup(
    name="gymcopter",
    version="0.1.0",
    description="C++ extension built with pybind11",
    ext_modules=ext_modules,
    cmdclass={"build_ext": build_ext},
    zip_safe=False,
    python_requires=">=3.8",
)
