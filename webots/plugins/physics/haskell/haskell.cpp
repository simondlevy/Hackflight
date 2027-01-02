/* 
 * Haskell physics plugin custom for Hackflight Webots-based simulator
 *
 *  Copyright (C) 2027 Simon D. Levy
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

// C 
#include <chrono>
#include <cstdio>

// Webots
#include <plugins/physics.h>

// Hackflight
#define _MAIN
#include <sim/simulator.hpp>
#include <sim/vehicles/quadx/apexquad.hpp>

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
            hf::Vec4 setpoint;
            hf::Vec2 wind_speed;

        } message_t;

        dBodyID robot_body;

        PluginHelper() : PluginHelper(hf::Pose()) {}

        PluginHelper(const hf::Pose & pose)
        {
            simulator_ = hf::Simulator(pose);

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
            }

            return message;
        }

        void RunSimulator(
                hf::Simulator::EffectorFun effector_fun,
                const hf::Dynamics::VehicleParams & vehicle_params,
                const hf::Vec2& wind_speed,
                const hf::Mode mode,
                const hf::Vec4 & setpoint,
                const hf::PidController::ControlLevel pid_control_level =
                hf::PidController::kControlPosHold)
        {
            simulator_ = hf::Simulator::Step(
                    simulator_,
                    mode,
                    setpoint,
                    effector_fun,
                    vehicle_params,
                    pid_control_level,
                    wind_speed);
        }

        auto GetPose() -> hf::Pose
        {
            return hf::Simulator::GetPose(simulator_);
        }

        auto GetPoseDerivative() -> hf::Pose
        {
            return hf::Simulator::GetPoseDerivative(simulator_);
        }

        void SetDbody(
                const hf::Dynamics::VehicleParams vparams,
                const hf::Pose & pose)
        {
            // Extract location and rotation from pose
            const auto loc = pose.loc;
            const auto rot = pose.rot;

            // Add leg height to altitude to avoid sinking below floor
            const auto z = std::max(0.f, loc.z) + vparams.leg_height;

            // Negate Y to make leftward positive
            dBodySetPosition(robot_body, loc.x, -loc.y, z);

            // Turn Euler angles into quaternion, negating psi for nose-left
            // positive
            const auto phi = rot.x;
            const auto theta = rot.y;
            const auto psi = rot.z;
            const auto cr = (float)cos(phi / 2);
            const auto sr = (float)sin(phi / 2);
            const auto cp = (float)cos(theta / 2);
            const auto sp = (float)sin(theta / 2);
            const auto cy = (float)cos(-psi / 2);
            const auto sy = (float)sin(-psi / 2);

            const dQuaternion q = {
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy
            };

            dBodySetQuaternion(robot_body, q);
        }

        void WriteLog(
                const hf::Pose & pose,
                const hf::Mode mode,
                const hf::Vec4 cmd_setpoint,
                const hf::Dynamics::VehicleParams vparams)
        {
            const auto pid_setpoint =
                hf::Simulator::GetPidSetpoint(simulator_);

            const auto loc = pose.loc;
            const auto rot = pose.rot;

            std::fprintf(logfile_,
                    "%f,%d,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f\n",
                    GetCurrentTime(), mode,
                    thrust(cmd_setpoint), roll(cmd_setpoint),
                    pitch(cmd_setpoint), yaw(cmd_setpoint),
                    thrust(pid_setpoint), roll(pid_setpoint),
                    pitch(pid_setpoint), yaw(pid_setpoint),
                    loc.x, loc.y, loc.z+vparams.leg_height,
                    rot.x, rot.y, rot.z);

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

}; // class PluginHelper

static PluginHelper * helper_;

// This is called by Webots in the outer (display, kinematics) loop
DLLEXPORT void webots_physics_step() 
{
    const auto message = PluginHelper::GetMessage();

    const auto vparams = hf::ApexQuad::kVehicleParams;

    helper_->RunSimulator(
            hf::ApexQuad::Run,
            vparams,
            message.wind_speed,
            message.mode,
            message.setpoint,
            message.pid_control_level);

    const auto pose = helper_->GetPose();

    helper_->SetDbody(vparams, pose);

    helper_->WriteLog(pose, message.mode, message.setpoint, vparams);
}

DLLEXPORT void webots_physics_cleanup() 
{
    delete helper_;
}

DLLEXPORT void webots_physics_init() 
{
    helper_ = new PluginHelper();
}
