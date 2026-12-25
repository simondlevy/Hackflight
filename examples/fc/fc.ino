/*
   Hackflight quadcopter sketch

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
#include <SPI.h>
#include <Wire.h>

// Third-party libraries
#include <Adafruit_VL53L1X.h>
#include <BMI088.h>
#include <dshot-teensy4.hpp>  
#include <pmw3901.hpp>

// Hackflight library
#include <hackflight.h>
#include <firmware/debugger.hpp>
#include <firmware/fc/flight_control.hpp>
#include <firmware/fc/led.hpp>
#include <firmware/fc/optical_flow.hpp>
#include <mixers/quadx.hpp>

static constexpr uint8_t kVoltageInputPin = A9;
static const uint8_t kLedPin = 2;

static const auto kControlLevel = hf::PidController::kControlStabilize;

hf::Debugger debugger_;

// ZRanger -------------------------------------------------------------------

static Adafruit_VL53L1X vl53l1x_;

static void StartZRanger()
{
    Wire1.begin();
    Wire1.setClock(400000);
    delay(100);

    if (!vl53l1x_.begin(0x29, &Wire1)) {
        hf::Debugger::ReportForever("Unable to initialize VL53L1X");
    }

    if (!vl53l1x_.startRanging()) {
        hf::Debugger::ReportForever("VL53L1X failed to start ranging");
    }

    // Valid timing budgets: 15, 20, 33, 50, 100, 200 and 500ms
    vl53l1x_.setTimingBudget(50);
}

static auto ZRangerRead() -> float
{
    static float distance_;

    if (vl53l1x_.dataReady())  {

        distance_ = vl53l1x_.distance();

        // Prepare for another reading
        vl53l1x_.clearInterrupt();
    }

    return distance_;
}

// Optical flow --------------------------------------------------------------

static PMW3901 pmw3901_;

static void StartOpticalFlow()
{
    SPI.begin();

    if (!pmw3901_.begin()) {
        hf::Debugger::ReportForever("Unable to initialize PMW3901");
    }
}

static auto OpticalFlowRead() -> hf::OpticalFlowData
{
    int16_t dx = 0;
    int16_t dy = 0;
    auto moved = false; // we ignore this

    pmw3901_.readMotion(dx, dy, moved);

    return hf::OpticalFlowData(dx, dy);
}

// Receiver ------------------------------------------------------------------

static auto UpdateReceiver(hf::FlightController & fc)
    -> hf::FlightController
{
    while (Serial3.available()) {
        fc = hf::FlightController::ParseReceiverByte(
                fc, Serial3.read(), millis());
    }

    return fc;
}

// Imu -----------------------------------------------------------------------

static constexpr Bmi088Gyro::Range kGyroRange = Bmi088Gyro::RANGE_2000DPS;
static constexpr Bmi088Accel::Range kAccelRange = Bmi088Accel::RANGE_24G;

// The SDO pin should either be pulled low for the 0x18/0x68
// addresses, high for 0x19/0x69
static Bmi088Accel accel_ = Bmi088Accel(Wire, 0x18);
static Bmi088Gyro gyro_ = Bmi088Gyro(Wire, 0x68);

static auto ImuOkay(const int status) -> bool
{
    return status >= 0;
}

static void StartImu()
{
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

        hf::Debugger::ReportForever("Unable to start Imu");
    }
}
static auto DoImuUpdate(const hf::FlightController & fc)
    -> hf::FlightController
{
    static constexpr int16_t gyro_ranges[5] = {2000, 1000, 500, 250, 125};
    static constexpr int16_t accel_ranges[4] = {3, 6, 12, 24};

    gyro_.readSensor();
    const auto gx = gyro_.getGyroX_raw();
    const auto gy = gyro_.getGyroY_raw();
    const auto gz = gyro_.getGyroZ_raw();

    accel_.readSensor();
    const auto ax = accel_.getAccelX_raw();
    const auto ay = accel_.getAccelY_raw();
    const auto az = accel_.getAccelZ_raw();

    return hf::FlightController::UpdateImu(
            fc, millis(), 
            gx, gy, gz, gyro_ranges[kGyroRange],
            ax, ay, az, accel_ranges[kAccelRange]);
}

static auto UpdateImu(const hf::FlightController & fc)
    -> hf::FlightController
{
    return gyro_.getDrdyStatus() ? DoImuUpdate(fc) : fc;
}

// Hover deck (zranger + optical-flow fusion) --------------------------------

static auto UpdateHoverDeck(const hf::FlightController & fc)
    -> hf::FlightController
{
    return hf::FlightController::ShouldUpdateHover(fc) ?
        hf::FlightController::UpdateHover(fc, micros(), ZRangerRead(),
                OpticalFlowRead()) :
        fc;
}

// Battery voltage sensing ----------------------------------------------------

static auto UpdateVoltage(const hf::FlightController & fc)
    -> hf::FlightController
{
    return hf::FlightController::ShouldUpdateVoltage(fc) ?
        hf::FlightController::UpdateVoltage(
                fc, analogRead(kVoltageInputPin)) :
        fc;
}

// LED -----------------------------------------------------------------------

static void BlinkLed(const hf::FlightController & fc)
{
    const auto led_status = hf::FlightController::GetLedStatus(fc);
    if (led_status == hf::Led::kStatusOff) {
        digitalWrite(kLedPin, LOW);
    }
    else if (led_status == hf::Led::kStatusOn) {
        digitalWrite(kLedPin, HIGH);
    }
}

// Telemetry -----------------------------------------------------------------

static void SendTelemetry(const hf::FlightController & fc)
{
    if (hf::FlightController::ShouldSendTelemetry(fc)) {

        const auto telemetry_bytes =
            hf::FlightController::GetTelemetryBytes(fc);

        Serial3.write(telemetry_bytes.data(), telemetry_bytes.size());
    }
}

// Mixer / motors -------------------------------------------------------------

static hf::QuadXMixer mixer_;

//static std::vector<uint8_t> kMotorPins = {23, 0, 8, 7};
//static std::vector<uint8_t> kMotorPins = {4, 5, 2, 3};
static std::vector<uint8_t> kMotorPins = {5, 4, 7, 6};

DshotTeensy4 motors_ = DshotTeensy4(kMotorPins);

static void StartMotors()
{
    motors_.begin();
}

static auto MotorsGetValues() -> std::vector<float>
{
    return hf::QuadXMixer::NewGetMotorValues(mixer_);
}

static void RunMixerAndMotors(const hf::FlightController & fc)
{
    const auto setpoint = hf::FlightController::GetPidSetpoint(fc);

    // Run current PID setpoint through motor mixer
    mixer_ = hf::QuadXMixer::Run(setpoint);

    // Run motors if safe
    if (hf::FlightController::IsSafeToFly(fc)) {
        const auto motorvals = MotorsGetValues();
        debugger_.Report(motorvals);
        motors_.run(hf::FlightController::IsArmed(fc), motorvals);
    }
}

// Core (PID / timing) algorithm  --------------------------------------------

static auto UpdateCore(const hf::FlightController & fc) -> hf::FlightController
{
    return hf::FlightController::UpdateCore(fc, micros(),
            MotorsGetValues(), kControlLevel, true); // true = ignore flip
}

// Profiling -----------------------------------------------------------------

static void RunProfiler(const bool should_run=true)
{
    if (should_run) {
        static uint32_t count_;
        static uint32_t msec_;
        const auto msec = millis();
        if (msec - msec_ > 1000) {
            if (count_ > 0) {
                printf("%d\n", (int)count_);
            }
            count_ = 0;
            msec_ = msec;
        }
        count_++;
    }
}

// Spin-wait adapted from https://github.com/nickrehm/dRehmFlight
static void RunLoopDelay(const uint32_t freq, const uint32_t current_time)
{
  float invFreq = 1.0/freq*1000000.0;
  unsigned long checker = micros();

  //Sit in loop until appropriate time has passed
  while (invFreq > (checker - current_time)) {
    checker = micros();
  }
}

// Main ----------------------------------------------------------------------

void setup()
{
    // Start receiver comms
    Serial3.begin(115200);

    // Wait a sec for the receiver to kick in
    delay(1000);

    // Enable heartbeat LED
    pinMode(kLedPin, OUTPUT); 

    // Start the sensors
    StartImu();
    //StartZRanger();
    //StartOpticalFlow();

    (void)StartZRanger;
    (void)StartOpticalFlow;

    // Start motors
    StartMotors();
}

void loop()
{
    const auto current_time = micros();

    // Around 1750Hz seesms to work well
    //RunProfiler();
    (void)RunProfiler;

    // A data structure that maintains essential info about the 
    // flight-control status
    static hf::FlightController fc_;

    // Update the flight controller by passing it through a composition of
    // timed update functions
    /*
    fc_ = UpdateCore(
            UpdateVoltage(
                UpdateHoverDeck(
                    UpdateImu(
                        UpdateReceiver(fc_)))));*/

    (void)UpdateHoverDeck;

    fc_ = UpdateCore(UpdateVoltage(UpdateImu(UpdateReceiver(fc_))));

    // Blink LED to indicate status
    BlinkLed(fc_);

    // Run the mixer and motors on the final setpoint from the PID controller
    RunMixerAndMotors(fc_);

    // Periodically send telemetry (receiver data + vehicle state) to the
    // dongle
    SendTelemetry(fc_);

    RunLoopDelay(1900, current_time);
}
