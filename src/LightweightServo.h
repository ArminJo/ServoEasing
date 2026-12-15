/*
 * LightweightServo.h
 *
 *  Copyright (C) 2019-2026  Armin Joachimsmeyer
 *
 *  This file is part of ServoEasing https://github.com/ArminJo/ServoEasing.
 *
 *  ServoEasing is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *  See the GNU General Public License for more details.

 *  You should have received a copy of the GNU General Public License
 *  along with this program. If not, see <https://www.gnu.org/licenses/gpl-3.0.html>.
 *
 */

#ifndef _LIGHTWEIGHT_SERVO_H
#define _LIGHTWEIGHT_SERVO_H

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega328__) || defined (__AVR_ATmega328PB__) || defined(__AVR_ATmega2560__)

#define VERSION_LIGHTWEIGHT_SERVO "2.1.0"
#define VERSION_LIGHTWEIGHT_SERVO_MAJOR 2
#define VERSION_LIGHTWEIGHT_SERVO_MINOR 1
#define VERSION_LIGHTWEIGHT_SERVO_PATCH 0

/*
 * Macro to convert 3 version parts into an integer
 * To be used in preprocessor comparisons, such as #if VERSION_LIGHTWEIGHT_SERVO_HEX >= VERSION_HEX_VALUE(2, 1, 0)
 */
#if !defined(VERSION_HEX_VALUE)
#define VERSION_HEX_VALUE(major, minor, patch) (((major) << 16) | ((minor) << 8) | (patch))
#endif
#define VERSION_LIGHTWEIGHT_SERVO_HEX  VERSION_HEX_VALUE(VERSION_LIGHTWEIGHT_SERVO_MAJOR, VERSION_LIGHTWEIGHT_SERVO_MINOR, VERSION_LIGHTWEIGHT_SERVO_PATCH)

#include <Arduino.h> // for register definitions, map(), Serial and uint8_t

/*
 * Activating this saves 60 bytes program space. You must then use the init functions initLightweightServoPin*() manually.
 */
//#define DISABLE_SERVO_TIMER_AUTO_INITIALIZE
//
#define ISR_COUNT_FOR_20_MILLIS     (F_CPU / (8 * 50)) // 40000 For 50 Hz, 20 ms using a prescaler of 8
#define ISR_COUNT_FOR_2_5_MILLIS    (F_CPU / (8 * 400)) // 5000 For 400 Hz, 2.5 ms using a prescaler of 8.
#if !defined(ISR_COUNT_DEFAULT)
#define ISR_COUNT_DEFAULT           ISR_COUNT_FOR_20_MILLIS // 20 ms. You can modify this if you have servos which accept a higher rate
#endif

#if defined(__AVR_ATmega2560__)
#define LIGHTWEIGHT_SERVO_CHANNEL_A_PIN   46
#define LIGHTWEIGHT_SERVO_CHANNEL_B_PIN   45
#define LIGHTWEIGHT_SERVO_CHANNEL_C_PIN   44 // Not supported by ServoEasing
#elif defined(__AVR_ATmega328P__) || defined(__AVR_ATmega328__) || defined (__AVR_ATmega328PB__)
#define LIGHTWEIGHT_SERVO_CHANNEL_A_PIN    9
#define LIGHTWEIGHT_SERVO_CHANNEL_B_PIN   10
#endif

void initLightweightServoPins(); // currently only pin 44 = OC5C/PL5, 45 = OC5B/PL4 + 46 = OC5A/PL3 on 2560 and pin 9 = OC1A + 10 = OC1B on 328
void checkAndInitLightweightServoPin(uint8_t aPin);
void deinitLightweightServoPin(uint8_t aPin); // Set pin to input and disable non-inverting Compare Output mode

int writeLightweightServoPin(int aDegree, uint8_t aPin, bool aUpdateFast = false);
// The last parameter requires 8 byte more than DISABLE_SERVO_TIMER_AUTO_INITIALIZE, if false, but saves around 60 bytes anyway
void writeMicrosecondsLightweightServoPin(int aMicroseconds, uint8_t aPin, bool aUpdateFast = false, bool aDoAutoInit = true);

void setLightweightServoPulseMicrosFor0And180Degree(int aMicrosecondsForServo0Degree, int aMicrosecondsForServo180Degree);
void setLightweightServoRefreshRate(unsigned int aRefreshPeriodMicroseconds);

// convenience functions
int DegreeToMicrosecondsLightweightServo(int aDegree);
int MicrosecondsToDegreeLightweightServo(int aMicroseconds);

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega328__) || defined (__AVR_ATmega328PB__)
#define ISR1_COUNT_FOR_20_MILLIS    ISR_COUNT_FOR_20_MILLIS
#define ISR1_COUNT_FOR_2_5_MILLIS   ISR_COUNT_FOR_2_5_MILLIS

/*
 * Old and fast ATmega328 functions
 * Uses timer1 and Pin 9 + 10 as output
 */
void initLightweightServoPin9And10() __attribute__ ((deprecated ("Renamed to initLightweightServoPins()"))); // deprecated
void initLightweightServoPin9();    // Disables Pin 10!
void initLightweightServoPin10();   // Disables Pin 9!
void initLightweightServoPin9_10(bool aUsePin9, bool aUsePin10);
void deinitLightweightServoPin9_10(bool aUsePin9, bool aUsePin10);

void write9(int aDegree, bool aUpdateFast = false); // Pin 9 / Channel A
void writeMicroseconds9(int aMicroseconds, bool aUpdateFast = false);
void writeMicroseconds9Direct(int aMicroseconds);

void write10(int aDegree, bool aUpdateFast = false); // Pin 10 / Channel B
void writeMicroseconds10(int aMicroseconds, bool aUpdateFast = false);
void writeMicroseconds10Direct(int aMicroseconds);

int writeLightweightServo(int aDegree, bool aUsePin9, bool aUpdateFast = false);
#if defined(DISABLE_SERVO_TIMER_AUTO_INITIALIZE)
__attribute__((noinline)) // Otherwise LTO inlines it at every call, which needs more program memory than is saved
#endif
void writeMicrosecondsLightweightServo(int aMicroseconds, bool aUsePin9, bool aUpdateFast = false);
#endif // Old and fast ATmega328 functions

class LightweightServo {
public:
    uint8_t attach(int aPin);
    uint8_t attach(int aPin, int aMicrosecondsForServo0Degree, int aMicrosecondsForServo180Degree);
    void detach();
    void write(int aTargetDegreeOrMicrosecond);
    void writeMicroseconds(int aTargetMicrosecond); // Write pulse width in microseconds
    /*
     * Variables to enable adjustment for different servo types
     * 544 and 2400 are values compatible with standard arduino values
     */
    int MicrosecondsForServo0Degree = 544;
    int MicrosecondsForServo180Degree = 2400;
    uint8_t LightweightServoPin = 0; // 0 -> not attached
};

#endif // defined(__AVR_ATmega328P__) || defined(__AVR_ATmega328__) || defined (__AVR_ATmega328PB__) || defined(__AVR_ATmega2560__)

/*
 * Version 2.1.0 - 12/2026
 * - Added macro ISR_COUNT_DEFAULT to change the default refresh period of 20 ms.
 * - Auto initialization now also works if analogWrite() was used on the pin before.
 * - LightweightServo.h now includes Arduino.h, so it can be used in plain .cpp files.
 * - Replaced example TwoServos by LightweightServoExample, which also supports ATmega2560.
 * - DISABLE_SERVO_TIMER_AUTO_INITIALIZE now also saves program memory for ATmega328 if LTO is enabled.
 *
 * Version 2.0.0 - 10/2024
 * - Improved API.
 * - Support for ATmega2560.
 *
 * Version 1.1.0 - 11/2020
 * - Improved API.
 */

#endif // _LIGHTWEIGHT_SERVO_H
