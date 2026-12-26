#pragma once

#include <datatypes.hpp>

namespace hf {

    class Dynamics {

        public:

            // Vehicle state first derivative (Equation 12)
            VehicleState dstate;

            // Flag for whether we're airborne and can update dynamics
            bool airborne;

    }; // class Dynamics

} // namespace hf
