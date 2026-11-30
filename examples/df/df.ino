/*
   Hackflight quadcopter sketch using MPU6050 IMU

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

// C++ STL
#include <vector>

// Standard Arduino libraries
#include <Wire.h>   

// Third-party libraries
#include <dshot-teensy4.hpp>  

// Hackflight library
#include <hackflight.h>
#include <datatypes.hpp>
#include <firmware/debugger.hpp>
#include <firmware/msp/__messages__.h>
#include <firmware/msp/parser.hpp>
#include <mixers/quadx.hpp>

// Local libraries
#include "src/MPU6050/MPU6050.h"
#include "estimator.hpp"

#define GYRO_250DPS 
#define ACCEL_2G 

#define GYRO_FS_SEL_250    MPU6050_GYRO_FS_250
#define GYRO_FS_SEL_500    MPU6050_GYRO_FS_500
#define GYRO_FS_SEL_1000   MPU6050_GYRO_FS_1000
#define GYRO_FS_SEL_2000   MPU6050_GYRO_FS_2000
#define ACCEL_FS_SEL_2     MPU6050_ACCEL_FS_2
#define ACCEL_FS_SEL_4     MPU6050_ACCEL_FS_4
#define ACCEL_FS_SEL_8     MPU6050_ACCEL_FS_8
#define ACCEL_FS_SEL_16    MPU6050_ACCEL_FS_16

#if defined GYRO_250DPS
#define GYRO_SCALE GYRO_FS_SEL_250
#define GYRO_SCALE_FACTOR 131.0
#elif defined GYRO_500DPS
#define GYRO_SCALE GYRO_FS_SEL_500
#define GYRO_SCALE_FACTOR 65.5
#elif defined GYRO_1000DPS
#define GYRO_SCALE GYRO_FS_SEL_1000
#define GYRO_SCALE_FACTOR 32.8
#elif defined GYRO_2000DPS
#define GYRO_SCALE GYRO_FS_SEL_2000
#define GYRO_SCALE_FACTOR 16.4
#endif

#if defined ACCEL_2G
#define ACCEL_SCALE ACCEL_FS_SEL_2
#define ACCEL_SCALE_FACTOR 16384.0
#elif defined ACCEL_4G
#define ACCEL_SCALE ACCEL_FS_SEL_4
#define ACCEL_SCALE_FACTOR 8192.0
#elif defined ACCEL_8G
#define ACCEL_SCALE ACCEL_FS_SEL_8
#define ACCEL_SCALE_FACTOR 4096.0
#elif defined ACCEL_16G
#define ACCEL_SCALE ACCEL_FS_SEL_16
#define ACCEL_SCALE_FACTOR 2048.0
#endif

static MPU6050 mpu6050;

static Estimator estimator;

static constexpr float i_limit = 25.0;     
static constexpr float kMaxRollPitchAngle = 30.0;     
static constexpr float kMaxYawAngle = 160.0;     

static constexpr float Kp_roll_angle = 0.2;    
static constexpr float Ki_roll_angle = 0.3;    
static constexpr float Kd_roll_angle = 0.05;   
static constexpr float Kp_pitch_angle = 0.2;   
static constexpr float Ki_pitch_angle = 0.3;   
static constexpr float Kd_pitch_angle = 0.05;  

static constexpr float Kp_roll_rate = 0.15;    
static constexpr float Ki_roll_rate = 0.2;     
static constexpr float Kd_roll_rate = 0.0002;  
static constexpr float Kp_pitch_rate = 0.15;   
static constexpr float Ki_pitch_rate = 0.2;    
static constexpr float Kd_pitch_rate = 0.0002; 

static constexpr float Kp_yaw = 0.3;           
static constexpr float Ki_yaw = 0.05;          
static constexpr float Kd_yaw = 0.00015;       

static constexpr int kLoopFreq = 2000;

static float thro_des;

static float roll_PID, pitch_PID, yaw_PID;

static float m1_command_scaled, m2_command_scaled, m3_command_scaled,
      m4_command_scaled; 

static int m1_command_PWM, m2_command_PWM, m3_command_PWM, m4_command_PWM;

static bool is_armed;
static bool is_arming_button_down;

static std::vector<uint8_t> kMotorPins = {23, 0, 8, 7};
static DshotTeensy4 motors_ = DshotTeensy4(kMotorPins);

static hf::MspParser receiver_parser_;
static hf::Setpoint receiver_setpoint_;

//////////////////////////////////////////////////////////////////////////////

static auto GetReceiverAxisValue(const uint8_t index) -> float
{
    return hf::MspParser::GetShort(receiver_parser_, index) / 2048.f;
}

static void ParseReceiverByte(
        const uint8_t bite,
        const uint32_t msec)
{
    receiver_parser_ = hf::MspParser::Parse(receiver_parser_, bite);

    const auto got_new_message =
        hf::MspParser::GetId(receiver_parser_) == kMspSetChannels;

    receiver_setpoint_ = got_new_message ?

        hf::Setpoint(
                GetReceiverAxisValue(0),
                GetReceiverAxisValue(1),
                GetReceiverAxisValue(2),
                GetReceiverAxisValue(3)) :

        receiver_setpoint_;

    is_arming_button_down = hf::MspParser::GetShort(receiver_parser_, 4) > 0;

    thro_des = (receiver_setpoint_.thrust + 1) / 2;
}


static void RunMotorMixer()
{
    static hf::QuadXMixer mixer_;

    const auto setpoint = hf::Setpoint(
            thro_des, roll_PID, pitch_PID, yaw_PID);

    mixer_ = hf::QuadXMixer::Run(setpoint);

    m1_command_scaled = mixer_.rr_cw;
    m2_command_scaled = mixer_.rf_ccw;
    m3_command_scaled = mixer_.lr_ccw;
    m4_command_scaled = mixer_.lf_cw;
}

static auto IsThrottleDown() -> bool
{
    return receiver_setpoint_.thrust < -0.92;
}

static void UpdateArmingStatus()
{
    if (is_arming_button_down && IsThrottleDown()) {
        is_armed = true;
    }
}

static void InitImu()
{

    Wire.begin();
    Wire.setClock(1000000); 

    mpu6050.initialize();

    if (mpu6050.testConnection() == false) {
        Serial.println("MPU6050 initialization unsuccessful");
        Serial.println("Check MPU6050 wiring or try cycling power");
        while(1) {}
    }

    mpu6050.setFullScaleGyroRange(GYRO_SCALE);
    mpu6050.setFullScaleAccelRange(ACCEL_SCALE);
}

static void RunPidControl(const float dt)
{
    static float integral_roll, integral_roll_prev;
    const auto roll_des = receiver_setpoint_.roll * 2 * kMaxRollPitchAngle;
    const auto error_roll = roll_des - estimator.state_phi;
    integral_roll = integral_roll_prev + error_roll*dt;
    if (IsThrottleDown()) {   
        integral_roll = 0;
    }
    integral_roll = constrain(integral_roll, -i_limit, i_limit); 
    const auto derivative_roll = estimator.GyroX;
    roll_PID = 0.01*(Kp_roll_angle*error_roll + Ki_roll_angle*integral_roll -
            Kd_roll_angle*derivative_roll); 

    static float integral_pitch, integral_pitch_prev;
    const auto pitch_des = receiver_setpoint_.pitch * kMaxRollPitchAngle;
    const auto error_pitch = pitch_des - estimator.state_theta;
    integral_pitch = integral_pitch_prev + error_pitch*dt;
    if (IsThrottleDown()) {   
        integral_pitch = 0;
    }
    integral_pitch = constrain(integral_pitch, -i_limit, i_limit); 
    const auto derivative_pitch = estimator.GyroY;
    pitch_PID = .01*(Kp_pitch_angle*error_pitch + Ki_pitch_angle*integral_pitch
            - Kd_pitch_angle*derivative_pitch); 

    static float error_yaw_prev, integral_yaw, integral_yaw_prev;
    const auto yaw_des = receiver_setpoint_.yaw * 1.2 * kMaxYawAngle;
    const auto error_yaw = yaw_des - estimator.state_dpsi;
    integral_yaw = integral_yaw_prev + error_yaw*dt;
    if (IsThrottleDown()) {   
        integral_yaw = 0;
    }
    integral_yaw = constrain(integral_yaw, -i_limit, i_limit); 
    const auto derivative_yaw = (error_yaw - error_yaw_prev)/dt; 
    yaw_PID = .01*(Kp_yaw*error_yaw + Ki_yaw*integral_yaw +
            Kd_yaw*derivative_yaw); 

    integral_roll_prev = integral_roll;

    integral_pitch_prev = integral_pitch;

    error_yaw_prev = error_yaw;
    integral_yaw_prev = integral_yaw;
}

static void ScaleCommands() 
{
    m1_command_PWM = m1_command_scaled*125 + 125;
    m2_command_PWM = m2_command_scaled*125 + 125;
    m3_command_PWM = m3_command_scaled*125 + 125;
    m4_command_PWM = m4_command_scaled*125 + 125;

    m1_command_PWM = constrain(m1_command_PWM, 125, 250);
    m2_command_PWM = constrain(m2_command_PWM, 125, 250);
    m3_command_PWM = constrain(m3_command_PWM, 125, 250);
    m4_command_PWM = constrain(m4_command_PWM, 125, 250);
}

static void CutThrottleOnDisarm()
{
    if (!is_arming_button_down  || !is_armed) {
        is_armed = false;
        m1_command_PWM = 120;
        m2_command_PWM = 120;
        m3_command_PWM = 120;
        m4_command_PWM = 120;
    }
}

static void RunLoopDelay(const unsigned long current_time)
{
    const float invFreq = 1.0/kLoopFreq*1000000.0;

    unsigned long checker = micros();

    while (invFreq > (checker - current_time)) {
        checker = micros();
    }
}

static void BlinkLed(const unsigned long current_time)
{
    static unsigned long blink_counter, blink_delay;
    static bool blinkAlternate;

    if (current_time - blink_counter > blink_delay) {
        blink_counter = micros();
        digitalWrite(13, blinkAlternate); 

        if (blinkAlternate == 1) {
            blinkAlternate = 0;
            blink_delay = 100000;
        }
        else if (blinkAlternate == 0) {
            blinkAlternate = 1;
            blink_delay = 2000000;
        }
    }
}

static float scaleMotor(const int pwm)
{
    return (pwm - 125.) / 125;
}

static void RunMotors()
{
    const std::vector<float> motorvals = {
        scaleMotor(m1_command_PWM),
        scaleMotor(m2_command_PWM),
        scaleMotor(m3_command_PWM),
        scaleMotor(m4_command_PWM)
    };
    motors_.run(is_armed, motorvals);
}

void ReportLoopRate(const float dt)
{
    static hf::Debugger debugger_;
    debugger_.ReportFloat("Loop rate", 1e6*dt);
}

//////////////////////////////////////////////////////////////////////////////

void serialEvent3(void)
{
    while (Serial3.available()) {
        ParseReceiverByte(Serial3.read(), millis());
    }
}

//////////////////////////////////////////////////////////////////////////////

void setup()
{
    pinMode(13, OUTPUT); 
    digitalWrite(13, HIGH);

    motors_.begin();
    delay(5);

    Serial3.begin(115000);

    InitImu();

    delay(10);

    m1_command_PWM = 125; 
    m2_command_PWM = 125;
    m3_command_PWM = 125;
    m4_command_PWM = 125;
}

void loop()
{
    static unsigned long prev_time;
    static unsigned long current_time;

    prev_time = current_time;      
    current_time = micros();      
    const float dt = (current_time - prev_time)/1000000.0;

    BlinkLed(current_time); 

    UpdateArmingStatus(); 

    int16_t AcX,AcY,AcZ,GyX,GyY,GyZ;
    mpu6050.getMotion6(&AcX, &AcY, &AcZ, &GyX, &GyY, &GyZ);
    estimator.FilterImuData(
            AcX, AcY, AcZ, ACCEL_SCALE_FACTOR,
            GyX, GyY, GyZ, GYRO_SCALE_FACTOR);; 

    estimator.EstimateState(
            estimator.GyroX, -estimator.GyroY, -estimator.GyroZ,
            -estimator.AccX, estimator.AccY, estimator.AccZ, dt); 

    RunPidControl(dt); 

    RunMotorMixer(); 

    ScaleCommands(); 

    CutThrottleOnDisarm(); 

    RunMotors();

    RunLoopDelay(current_time); 

    //ReportLoopRate(dt);
}
