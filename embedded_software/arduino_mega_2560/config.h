// =============================================================================
//  Robot hand firmware - hardware configuration for the Arduino Mega 2560
// =============================================================================
//  Adapt this file to your wiring. Everything else in the sketch is generic.
//
//  Every finger has two servos (tendons):
//    base servo        bends only the base joint (MCP)
//    all-joints servo  bends all joints of the finger (MCP, PIP, DIP)
//
//  Servo order (index 0..9) is used everywhere (firmware, serial protocol,
//  ROS 2 parameters):
//      0 thumb base    1 thumb all joints
//      2 index base    3 index all joints
//      4 middle base   5 middle all joints
//      6 ring base     7 ring all joints
//      8 little base   9 little all joints
//  i.e. finger = i / 2, even index = base servo, odd index = all-joints servo.
// =============================================================================
#pragma once

#include <Arduino.h>

#define FW_VERSION  "2.0.0"
#define BOARD_NAME  "MEGA2560"
#define SERIAL_BAUD 115200

// ----------------------------------------------------------------------------
//  Servos
// ----------------------------------------------------------------------------
#define NUM_FINGERS 5
#define NUM_SERVOS  (2 * NUM_FINGERS)

// Signal pins. Any digital pin works with the Servo library. Note: on the Mega
// the Servo library uses Timer5, which disables analogWrite() on pins 44-46.
static const uint8_t SERVO_PINS[NUM_SERVOS] = {51, 25, 49, 27, 45, 31, 43, 33, 39, 37};

// Pulse width (microseconds) that corresponds to 0 deg and 180 deg (SG90).
static const uint16_t SERVO_MIN_US[NUM_SERVOS] = {500, 500, 500, 500, 500, 500, 500, 500, 500, 500};
static const uint16_t SERVO_MAX_US[NUM_SERVOS] = {2500, 2500, 2500, 2500, 2500, 2500, 2500, 2500, 2500, 2500};

// Servo angle (deg) with the finger stretched (open) and rolled in (closed).
// Measured on the assembled hand (one servo at a time); the thumb open angles
// were then opened 10 deg further. At 90 deg the servo lever is horizontal.
// The servos never leave the range between these two values (hard limits,
// independent of what the PC sends).
// Keep in sync with servo_open_deg / servo_closed_deg in
// ros2_ws/src/robothand_interface/config/robothand_interface.yaml.
static const float SERVO_OPEN_DEG[NUM_SERVOS]   = {135.0,  75.0, 115.0,   0.0, 115.0,   0.0, 115.0,   0.0, 125.0,   0.0};
static const float SERVO_CLOSED_DEG[NUM_SERVOS] = { 50.0, 179.0,  70.0, 179.0,  70.0, 179.0,  70.0, 179.0,  70.0, 179.0};

// Tendon coupling: when the base servo has turned by x deg away from "open",
// the all-joints servo of the same finger must have turned by at least
// FLEX_PER_BASE * x deg away from "open" (its tendon runs over the base joint
// too). The firmware enforces this on every target and during the ramps, so
// no string is over-stretched - even by raw servo commands.
#define FLEX_PER_BASE 1.0

// Default maximum servo speed (deg/s). 0 = no ramping (jump to target).
#define DEFAULT_MAX_SPEED_DEG_S 180.0

// Interval of the motion ramp generator (ms).
#define CONTROL_PERIOD_MS 10

// Delay between switching on two servos (ms) - avoids a large current peak
// when all servos start at the same time.
#define ATTACH_STAGGER_MS 30

// If > 0: servos are detached (go limp) when no command was received for this
// time (ms). 0 disables the watchdog (servos hold their last position).
#define COMMAND_TIMEOUT_MS 0

// ----------------------------------------------------------------------------
//  Telemetry
// ----------------------------------------------------------------------------
#define DEFAULT_TELEMETRY_HZ 50   // 0 = off, max 200
#define MAX_TELEMETRY_HZ     200

// ----------------------------------------------------------------------------
//  Strain gauges (optional, for future use)
// ----------------------------------------------------------------------------
#define SG_SOURCE_NONE   0  // no strain gauges, no "G" telemetry lines
#define SG_SOURCE_ANALOG 1  // amplified bridge (e.g. INA125 / HX710 analog) on ADC pins
#define SG_SOURCE_HX711  2  // one HX711 24-bit bridge ADC per gauge, shared SCK line

#ifndef STRAIN_GAUGE_SOURCE  // can be overridden with -DSTRAIN_GAUGE_SOURCE=...
#define STRAIN_GAUGE_SOURCE SG_SOURCE_NONE   // no gauges mounted yet
#endif
#define NUM_STRAIN_GAUGES   5

// SG_SOURCE_ANALOG: analog input pins and oversampling (averaged samples)
static const uint8_t SG_ANALOG_PINS[NUM_STRAIN_GAUGES] = {A0, A1, A2, A3, A4};
#define SG_ANALOG_OVERSAMPLING 4

// SG_SOURCE_HX711: one DOUT pin per HX711, all share one SCK pin
// (avoid the servo pins 25..51 listed above)
static const uint8_t HX711_DOUT_PINS[NUM_STRAIN_GAUGES] = {22, 24, 26, 28, 30};
#define HX711_SCK_PIN 23
// Extra clock pulses after the 24 data bits select the next conversion:
// 1 = channel A gain 128, 2 = channel B gain 32, 3 = channel A gain 64
#define HX711_GAIN_PULSES 1
