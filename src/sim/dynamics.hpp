#pragma once

namespace hf {

    class Dynamics {

        public:

            // Vehicle state (Equation 11)
            VehicleState state_;

            // Vehicle state first derivative (Equation 12)
            VehicleState dstate_;

            // Flag for whether we're airborne and can update dynamics
            bool airborne_;

    }; // class Dynamics

} // namespace hf
