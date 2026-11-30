#pragma once

static constexpr float B_madgwick = 0.04;  
static constexpr float B_accel = 0.14;     
static constexpr float B_gyro = 0.1;       

static float AccErrorX = 0.0;
static float AccErrorY = 0.0;
static float AccErrorZ = 0.0;
static float GyroErrorX = 0.0;
static float GyroErrorY= 0.0;
static float GyroErrorZ = 0.0;

static float AccX, AccY, AccZ;
static float AccX_prev, AccY_prev, AccZ_prev;
static float GyroX, GyroY, GyroZ;
static float GyroX_prev, GyroY_prev, GyroZ_prev;
static float state_phi, state_theta, state_dpsi;
static float q0 = 1.0f; 
static float q1 = 0.0f;
static float q2 = 0.0f;
static float q3 = 0.0f;

static void FilterImuData(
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




