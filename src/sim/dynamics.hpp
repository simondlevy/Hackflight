#pragma once

namespace hf {

    class Dynamics {

        public:

            // Vehicle state (Equation 11)
            VehicleState state;

            // Vehicle state first derivative (Equation 12)
            VehicleState dstate;

            // Flag for whether we're airborne and can update dynamics
            bool airborne;

    }; // class Dynamics

} // namespace hf
