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




