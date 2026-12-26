/* 
 * Webots custom physics plugin support for Hackflight
 *
 *  Copyright (C) 2025 Simon D. Levy
 *
 *  This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 *  This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http:--www.gnu.org/licenses/>.
 */

#pragma once

// C 
#include <chrono>
#include <cstdio>

// Webots
#include <plugins/physics.h>

// Hackflight
#define _MAIN
#include <num.hpp>
#include <sim/simulator.hpp>

class PluginHelper {

    private:

        static constexpr char kRobotName[] = "robot";

        static constexpr char kPathVariableName[] = "WEBOTS_PATH";

        // Platform-independent simulator simulator loop
        hf::Simulator simulator_;

    public:

        typedef struct {

            hf::Mode mode;
            hf::PidController::ControlLevel pid_control_level;
            hf::Axes setpoint;
            hf::Simulator::WindSpeed wind_speed;

        } message_t;

        dBodyID robot_body;

        PluginHelper() : PluginHelper(0, 0, 0, 0, 0, 0) {}

        PluginHelper(const float x, const float y, const float z,
                const float phi, const float theta, const float psi)
        {
            simulator_ = hf::Simulator( x, y, z, phi, theta, psi);

            robot_body = InitBody(kRobotName);

            const auto pwd = getenv(kPathVariableName);
            char log_path[256] = {};
            sprintf(log_path, "%s/log.csv", pwd);
            logfile_ = fopen(log_path, "w");
            std::fprintf(logfile_,
                    "time,mode,"
                    "cmd_thr,cmd_rol,cmd_pit,cmd_yaw,"
                    "pid_thr,pid_rol,pid_pit,pid_yaw,"
                    "x,y,z,phi,theta,psi\n");

            clock_start_ = std::chrono::steady_clock::now();
            sec_start_ = 0;
        }

        static dBodyID InitBody(const char * name)
        {
            auto body = dWebotsGetBodyFromDEF(name);

            if (body == NULL) {

                dWebotsConsolePrintf("webots_physics_init :: ");
                dWebotsConsolePrintf("error : could not get body of %s.\r\n", name);
            }
            else {

                dBodySetGravityMode(body, 0);
            }

            return body;
        }

        // Get sim info from main program
        static auto GetMessage() -> message_t
        {
            int bytes_received = 0;

            const auto buffer = (message_t *)dWebotsReceive(&bytes_received);

            message_t message = {};

            const auto ready = bytes_received == sizeof(message_t);

            if (ready) {
                memcpy(&message, buffer, sizeof(message));
                const auto ws = message.wind_speed;
                printf("n=%+3.3f e=%+3.3f\n", ws.north, ws.east);
            }

            return message;
        }

        auto RunSimulator(
                hf::Simulator::EffectorFun effector_fun,
                const hf::Simulator::VehicleParams & vehicle_params,
                const hf::Simulator::WindSpeed & wind_speed,
                const hf::Mode mode,
                const hf::Axes & setpoint,
                const hf::PidController::ControlLevel pid_control_level =
                hf::PidController::kControlPosHold) -> hf::VehicleState
        {
            simulator_ = hf::Simulator::Step(
                    simulator_,
                    mode,
                    setpoint,
                    effector_fun,
                    vehicle_params,
                    wind_speed,
                    pid_control_level);

            return hf::Simulator::GetState(simulator_);
        }

        void SetDbody(
                const hf::Simulator::VehicleParams vparams,
                const hf::VehicleState & state)
        {
            // Add leg height to altitude to avoid sinking below floor
            const auto z = std::max(0.f, state.z) + vparams.leg_height;

            // Negate Y to make leftward positive
            dBodySetPosition(robot_body, state.x, -state.y, z);

            // Turn Euler angles into quaternion, negating psi for nose-left
            // positive

            const auto cr = (float)cos(state.phi / 2);
            const auto sr = (float)sin(state.phi / 2);
            const auto cp = (float)cos(state.theta / 2);
            const auto sp = (float)sin(state.theta / 2);
            const auto cy = (float)cos(-state.psi / 2);
            const auto sy = (float)sin(-state.psi / 2);

            const dQuaternion q = {
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy
            };

            dBodySetQuaternion(robot_body, q);
        }

        void WriteLog(
                const hf::VehicleState & state,
                const hf::Mode mode,
                const hf::Axes cmd_setpoint,
                const hf::Simulator::VehicleParams vparams)
        {
            const auto pid_setpoint =
                hf::Simulator::GetPidSetpoint(simulator_);

            std::fprintf(logfile_,
                    "%f,%d,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f\n",
                    GetCurrentTime(), mode,
                    cmd_setpoint.thrust, cmd_setpoint.roll,
                    cmd_setpoint.pitch, cmd_setpoint.yaw,
                    pid_setpoint.thrust, pid_setpoint.roll,
                    pid_setpoint.pitch, pid_setpoint.yaw,
                    state.x, state.y, state.z+vparams.leg_height,
                    state.phi, state.theta, state.psi);

            fflush(logfile_);

        }

    private:

        FILE * logfile_;

        std::chrono::steady_clock::time_point clock_start_;

        float sec_start_;

        auto GetCurrentTime() -> float
        {
            auto clock_end = std::chrono::steady_clock::now();
            auto elapsed =
                std::chrono::duration_cast<std::chrono::microseconds>(clock_end
                        - clock_start_).count();
            const float sec = elapsed / 1.e6;
            sec_start_ = sec_start_ == 0 ? sec : sec_start_;
            return sec - sec_start_;
        }
};
