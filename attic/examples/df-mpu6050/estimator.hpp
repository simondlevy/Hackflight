/*
   Madgwick filter for estate estimation

   Adapted from https://github.com/nickrehm/dRehmFlight

   Copyright (C) 2026 Simon D. Levy

   This program is free software: you can redistribute it and/or modify it
   under the terms of the GNU General Public License as published by the Free
   Software Foundation, in version 3.

   This program is distributed in the hope that it will be useful, but WITHOUT
   ANY WARRANTY without even the implied warranty of MERCHANTABILITY or FITNESS
   FOR A PARTICULAR PURPOSE. See the GNU General Public License for more
   details.

   You should have received a copy of the GNU General Public License along with
   this program. If not, see <http:--www.gnu.org/licenses/>.
 */

#pragma once

#include <hackflight.h>
#include <datatypes.hpp>

class Estimator {

    private:

        static constexpr float B_madgwick = 0.04;  
        static constexpr float B_accel = 0.14;     
        static constexpr float B_gyro = 0.1;       

        static constexpr float AccErrorX = 0.0;
        static constexpr float AccErrorY = 0.0;
        static constexpr float AccErrorZ = 0.0;
        static constexpr float GyroErrorX = 0.0;
        static constexpr float GyroErrorY= 0.0;
        static constexpr float GyroErrorZ = 0.0;

    public:

        hf::VehicleState state;

        void FilterImuData(
                const int16_t AcX, 
                const int16_t AcY, 
                const int16_t AcZ, 
                const float accel_scale_factor,
                const int16_t GyX, 
                const int16_t GyY, 
                const int16_t GyZ,
                const float gyro_scale_factor
                )
        {
            AccX = AcX / accel_scale_factor; 
            AccY = AcY / accel_scale_factor;
            AccZ = AcZ / accel_scale_factor;

            AccX = AccX - AccErrorX;
            AccY = AccY - AccErrorY;
            AccZ = AccZ - AccErrorZ;

            AccX = (1.0 - B_accel)*AccX_prev + B_accel*AccX;
            AccY = (1.0 - B_accel)*AccY_prev + B_accel*AccY;
            AccZ = (1.0 - B_accel)*AccZ_prev + B_accel*AccZ;
            AccX_prev = AccX;
            AccY_prev = AccY;
            AccZ_prev = AccZ;

            GyroX = GyX / gyro_scale_factor; 
            GyroY = GyY / gyro_scale_factor;
            GyroZ = GyZ / gyro_scale_factor;

            GyroX = GyroX - GyroErrorX;
            GyroY = GyroY - GyroErrorY;
            GyroZ = GyroZ - GyroErrorZ;

            GyroX = (1.0 - B_gyro)*GyroX_prev + B_gyro*GyroX;
            GyroY = (1.0 - B_gyro)*GyroY_prev + B_gyro*GyroY;
            GyroZ = (1.0 - B_gyro)*GyroZ_prev + B_gyro*GyroZ;
            GyroX_prev = GyroX;
            GyroY_prev = GyroY;
            GyroZ_prev = GyroZ;
        }

        void EstimateState(const float dt)
        {
            auto ax = -AccX;
            auto ay = AccY;
            auto az = AccZ;

            auto gx = GyroX;
            auto gy = -GyroY;
            auto gz = GyroZ;

            float recipNorm;
            float s0, s1, s2, s3;
            float qDot1, qDot2, qDot3, qDot4;
            float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2 ,_8q1, _8q2,
                  q0q0, q1q1, q2q2, q3q3;

            gx *= 0.0174533f;
            gy *= 0.0174533f;
            gz *= 0.0174533f;

            qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
            qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
            qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
            qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

            if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {

                recipNorm = InvSqrt(ax * ax + ay * ay + az * az);
                ax *= recipNorm;
                ay *= recipNorm;
                az *= recipNorm;

                _2q0 = 2.0f * q0;
                _2q1 = 2.0f * q1;
                _2q2 = 2.0f * q2;
                _2q3 = 2.0f * q3;
                _4q0 = 4.0f * q0;
                _4q1 = 4.0f * q1;
                _4q2 = 4.0f * q2;
                _8q1 = 8.0f * q1;
                _8q2 = 8.0f * q2;
                q0q0 = q0 * q0;
                q1q1 = q1 * q1;
                q2q2 = q2 * q2;
                q3q3 = q3 * q3;

                s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;

                s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay
                    - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;

                s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay
                    - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;

                s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2
                    * ay;

                recipNorm = InvSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3); 
                s0 *= recipNorm;
                s1 *= recipNorm;
                s2 *= recipNorm;
                s3 *= recipNorm;

                qDot1 -= B_madgwick * s0;
                qDot2 -= B_madgwick * s1;
                qDot3 -= B_madgwick * s2;
                qDot4 -= B_madgwick * s3;
            }

            q0 += qDot1 * dt;
            q1 += qDot2 * dt;
            q2 += qDot3 * dt;
            q3 += qDot4 * dt;

            recipNorm = InvSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
            q0 *= recipNorm;
            q1 *= recipNorm;
            q2 *= recipNorm;
            q3 *= recipNorm;

            // Assume Y axis points forward

            state.phi = -asin(constrain(-2.0f * (q1*q3 - q0*q2),
                        -0.999999,0.999999))*57.29577951; 

            state.dphi = GyroY;

            state.theta = -atan2(
                    q0*q1 + q2*q3, 0.5f - q1*q1 - q2*q2)*57.29577951; 

            state.dtheta = -GyroX;

            state.dpsi = -GyroZ; // Negate for nose-right positive
        }

    private:

        static float InvSqrt(float x)
        {
            return 1.0/sqrtf(x); 
        }

        float AccX, AccY, AccZ;
        float AccX_prev, AccY_prev, AccZ_prev;
        float GyroX, GyroY, GyroZ;
        float GyroX_prev, GyroY_prev, GyroZ_prev;

        float q0 = 1.0f; 
        float q1 = 0.0f;
        float q2 = 0.0f;
        float q3 = 0.0f;
};
