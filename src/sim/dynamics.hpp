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

            Dynamics() = default;

            Dynamics& operator=(const Dynamics& other) = default;

            Dynamics(const VehicleState & state, const VehicleState & dstate,
                    const bool airborne)
                : state_(state), dstate_(dstate), airborne_(airborne) {}

    }; // class Dynamics

} // namespace hf
