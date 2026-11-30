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
#include <BMI088.h>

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

#define GYRO_SCALE MPU6050_GYRO_FS_250
#define GYRO_SCALE_FACTOR 131.0

#define ACCEL_SCALE MPU6050_ACCEL_FS_2
#define MPU_ACCEL_SCALE_FACTOR 16384.0f

#define BMI_ACCEL_SCALE_FACTOR (16384.0f * 2 / 3)

static MPU6050 mpu6050;

static constexpr Bmi088Gyro::Range kGyroRange = Bmi088Gyro::RANGE_250DPS;
static constexpr Bmi088Accel::Range kAccelRange = Bmi088Accel::RANGE_3G;

// The SDO pin should either be pulled low for the 0x18/0x68
// addresses, high for 0x19/0x69
static Bmi088Accel accel_ = Bmi088Accel(Wire1, 0x18);
static Bmi088Gyro gyro_ = Bmi088Gyro(Wire1, 0x68);


static Estimator estimator_mpu;
static Estimator estimator_bmi;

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

static auto ImuOkay(const int status) -> bool
{
    return status >= 0;
}


static void InitImu()
{
    Wire.begin();
    Wire.setClock(1000000); 

    mpu6050.initialize();

    if (!mpu6050.testConnection()) {
        hf::Debugger::ReportForever("MPU6050 initialization failed");
    }

    mpu6050.setFullScaleGyroRange(GYRO_SCALE);
    mpu6050.setFullScaleAccelRange(ACCEL_SCALE);

    if (!(ImuOkay(gyro_.begin()) &&

        ImuOkay(accel_.begin()) &&

        ImuOkay(gyro_.setOdr(Bmi088Gyro::ODR_1000HZ_BW_116HZ)) &&

        ImuOkay(gyro_.setRange(kGyroRange)) &&

        ImuOkay(gyro_.pinModeInt3(
                    Bmi088Gyro::PIN_MODE_PUSH_PULL,
                    Bmi088Gyro::PIN_LEVEL_ACTIVE_HIGH)) &&

        ImuOkay(gyro_.mapDrdyInt3(true)) &&

        ImuOkay(accel_.setOdr(Bmi088Accel::ODR_1600HZ_BW_145HZ)) &&

        ImuOkay(accel_.setRange(kAccelRange)))) {

        hf::Debugger::ReportForever("BMI088 initialization failed");
    }
}

static void RunPidControl(const float dt)
{
    static float integral_roll, integral_roll_prev;
    const auto roll_des = receiver_setpoint_.roll * 2 * kMaxRollPitchAngle;
    const auto error_roll = roll_des - estimator_mpu.state.phi;
    integral_roll = integral_roll_prev + error_roll*dt;
    if (IsThrottleDown()) {   
        integral_roll = 0;
    }
    integral_roll = constrain(integral_roll, -i_limit, i_limit); 
    const auto derivative_roll = estimator_mpu.state.dphi;
    roll_PID = 0.01*(Kp_roll_angle*error_roll + Ki_roll_angle*integral_roll -
            Kd_roll_angle*derivative_roll); 

    static float integral_pitch, integral_pitch_prev;
    const auto pitch_des = receiver_setpoint_.pitch * kMaxRollPitchAngle;
    const auto error_pitch = pitch_des - estimator_mpu.state.theta;
    integral_pitch = integral_pitch_prev + error_pitch*dt;
    if (IsThrottleDown()) {   
        integral_pitch = 0;
    }
    integral_pitch = constrain(integral_pitch, -i_limit, i_limit); 
    const auto derivative_pitch = estimator_mpu.state.dtheta;
    pitch_PID = .01*(Kp_pitch_angle*error_pitch + Ki_pitch_angle*integral_pitch
            - Kd_pitch_angle*derivative_pitch); 

    static float error_yaw_prev, integral_yaw, integral_yaw_prev;
    const auto yaw_des = receiver_setpoint_.yaw * 1.2 * kMaxYawAngle;
    const auto error_yaw = yaw_des - estimator_mpu.state.dpsi;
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
    estimator_mpu.FilterImuData(
            AcX, AcY, AcZ, MPU_ACCEL_SCALE_FACTOR,
            GyX, GyY, GyZ, GYRO_SCALE_FACTOR);; 
    estimator_mpu.EstimateState(dt);

    gyro_.readSensor();
    GyX = gyro_.getGyroX_raw();
    GyY = gyro_.getGyroY_raw();
    GyZ = gyro_.getGyroZ_raw();
    accel_.readSensor();
    AcX = accel_.getAccelX_raw();
    AcY = accel_.getAccelY_raw();
    AcZ = accel_.getAccelZ_raw();
    estimator_bmi.FilterImuData(
            AcX, AcY, AcZ, BMI_ACCEL_SCALE_FACTOR,
            GyX, GyY, GyZ, GYRO_SCALE_FACTOR);; 
    estimator_bmi.EstimateState(dt);

    const std::vector<float> state = {
        estimator_mpu.state.phi,
        estimator_mpu.state.dphi,
        estimator_mpu.state.theta,
        estimator_mpu.state.dtheta,
        estimator_mpu.state.dpsi,
        estimator_bmi.state.phi,
        estimator_bmi.state.dphi,
        estimator_bmi.state.theta,
        estimator_bmi.state.dtheta,
        estimator_bmi.state.dpsi
    };

    static hf::Debugger debugger_;
    debugger_.CsvReport(state);

    RunPidControl(dt); 

    RunMotorMixer(); 

    ScaleCommands(); 

    CutThrottleOnDisarm(); 

    RunMotors();

    RunLoopDelay(current_time); 

    //ReportLoopRate(dt);
}
