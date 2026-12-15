/*
 * ServoEasing.hpp
 *
 *  Enables smooth movement from one servo position to another.
 *  Linear as well as other ease movements (e.g. cubic) for all servos attached to the Arduino Servo library are provided.
 *  Interface is in degree but internally only microseconds are used (also for PCA9685 expander since version 4.0.0),
 *  since the resolution is better and we avoid the map function on every Servo.write().
 *  The blocking functions wait for 20 ms since this is the default refresh time of the used Servo library.
 *
 *  The AVR Servo library supports only one timer, which means not more than 12 servos are supported using this library.
 *
 *  Internally we use microseconds. They are converted to PCA9685 units (4.88 us) only at the final write to the expander.
 *  So 0 degree is 544 us (111 units) and 180 degree is 2400 us (491 units).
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
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program. If not, see <https://www.gnu.org/licenses/gpl-3.0.html>.
 */

/*
 * This library can be configured at compile time by the following options / macros:
 * For more details see: https://github.com/ArminJo/ServoEasing?tab=readme-ov-file#compile-options--macros-for-this-library
 *
 * - USE_PCA9685_SERVO_EXPANDER         Enables the use of the PCA9685 I2C expander chip/board.
 * - USE_SERVO_LIB                      Use of PCA9685 normally disables use of regular servo library. You can force additional using of regular servo library by defining USE_SERVO_LIB.
 * - USE_LIGHTWEIGHT_SERVO_LIBRARY      Makes the servo pulse generating immune to other libraries blocking interrupts for a longer time like SoftwareSerial, Adafruit_NeoPixel and DmxSimple.
 * - PROVIDE_ONLY_LINEAR_MOVEMENT       Disables all but LINEAR movement. Saves up to 1540 bytes program memory.
 * - DISABLE_COMPLEX_FUNCTIONS          Disables the SINE, CIRCULAR, BACK, ELASTIC, BOUNCE and PRECISION easings.
 * - MAX_EASING_SERVOS                  Saves 6 byte RAM per servo.
 * - DISABLE_MICROS_AS_DEGREE_PARAMETER Disables passing also microsecond values as (target angle) parameter. Saves 128 bytes program memory.
 * - PRINT_FOR_SERIAL_PLOTTER           Generate serial output for Arduino Plotter (Ctrl-Shift-L).
 */

#ifndef _SERVO_EASING_HPP
#define _SERVO_EASING_HPP

#include <Arduino.h>

#include "ServoEasing.h"

#if defined(USE_LIGHTWEIGHT_SERVO_LIBRARY) && (defined(__AVR_ATmega328P__) || defined(__AVR_ATmega328__) || defined (__AVR_ATmega328PB__) || defined(__AVR_ATmega2560__))
#include "LightweightServo.hpp" // include sources of LightweightServo library
#endif

/*
 * Enable this to see information on each call.
 * Since there should be no library which uses Serial, it should only be enabled for development purposes.
 */
#if defined(TRACE)
#define LOCAL_TRACE
#define LOCAL_DEBUG // Propagate debug level
#else
//#define LOCAL_TRACE // This enables trace output only for this file
#  if defined(DEBUG)
#define LOCAL_DEBUG
#  else
//#define LOCAL_DEBUG // This enables debug output only for this file
#  endif
#endif

// Enable this if you want to measure timing by toggling pin12 on an arduino
//#define MEASURE_SERVO_EASING_INTERRUPT_TIMING
#if defined(MEASURE_SERVO_EASING_INTERRUPT_TIMING)
#include "digitalWriteFast.h"
#define TIMING_OUTPUT_PIN 12
#endif

#if defined(ESP8266) || defined(ESP32)
//#  if defined(ESP32)
//#include "esp_task_wdt.h" // for esp_task_wdt_reset();
//#  endif
#include "Ticker.h" // for ServoEasingInterrupt functions
Ticker Timer20ms;

// BluePill in 2 flavors
#elif defined(STM32F1xx)   // for "Generic STM32F1 series / STMicroelectronics:stm32" from STM32 Boards from STM32 cores of Arduino Board manager
// https://github.com/stm32duino/BoardManagerFiles/raw/master/STM32/package_stm_index.json
#include <HardwareTimer.h> // 4 timers and 3. timer is used for tone(), 2. for Servo
/*
 * Use timer 1 for ServoEasingInterrupt functions.
 * Timer 1 blocks PA8, PA9, PA10, PA11, so if you require one of them as Servo output, you must choose another timer.
 */
HardwareTimer Timer20ms(TIM1);

#elif defined(__STM32F1__) // or ARDUINO_ARCH_STM32F1 for "Generic STM32F103C series / stm32duino:STM32F1" from STM32F1 Boards (STM32duino.com) of Arduino Board manager
// http://dan.drown.org/stm32duino/package_STM32duino_index.json
#include <HardwareTimer.h>
#  if defined(STM32_HIGH_DENSITY)
HardwareTimer Timer20ms(7);  // 8 timers and 8. timer is used for tone()
#  else
/*
 * Use timer 3 for ServoEasingInterrupt functions.
 * Timer 3 blocks PA6, PA7, PB0, PB1, so if you required one of them as Servo output, you must choose another timer.
 */
HardwareTimer Timer20ms(3);  // 4 timers and 4. timer is used for tone()
#  endif

#elif defined(__SAM3X8E__)  // Arduino DUE
/*
 * Timer 0 to 5 are used by Servo library (by defining handlers)
 *
 * Timer 6 is TC2 channel 0
 * Timer 7 is TC2 channel 1
 * Timer 8 is TC2 channel 2
 *
 * We use timer 8 here
 */
#define TC_FOR_20_MS_TIMER      TC2
#define CHANNEL_FOR_20_MS_TIMER 2
#define ID_TC_FOR_20_MS_TIMER   ID_TC8 // Timer 8 is TC2 channel 2
#define IRQn_FOR_20_MS_TIMER    TC8_IRQn
#define HANDLER_FOR_20_MS_TIMER TC8_Handler

#elif defined(ARDUINO_ARCH_MBED) // Arduino Nano 33 BLE + Sparkfun Apollo3
mbed::Ticker Timer20ms;

/*************************************************************************************************************************************
 * RP2040 based boards for pico core
 * https://github.com/earlephilhower/arduino-pico
 * https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json
 * Can use any pin for PWM, no timer restrictions
 *************************************************************************************************************************************/
#elif defined(ARDUINO_ARCH_RP2040) // Raspberry Pi Pico, Adafruit Feather RP2040, etc.
#include "pico/time.h"
repeating_timer_t Timer20ms;
void handleServoTimerInterrupt();
// The timer callback has a parameter and a return value
bool handleServoTimerInterruptHelper(repeating_timer_t*) {
    handleServoTimerInterrupt();
    return true;
}

#elif defined(TEENSYDUINO)
// common for all Teensy
IntervalTimer Timer20ms;
#endif

volatile bool ServoEasing::sInterruptsAreActive = false; // true if interrupts are still active, i.e. at least one Servo is moving with interrupts.
#if defined(USE_PCA9685_SERVO_EXPANDER)
bool ServoEasing::sI2CIsInitializedAndExpanderIsReset = false;
#endif
/**
 * list to hold all ServoEasing Objects in order to move them together
 * Cannot use "static servo_t servos[MAX_SERVOS];" from Servo library since it is static :-(
 */
uint_fast8_t ServoEasing::sServoArrayMaxIndex = 0; // maximum index of an attached servo in ServoEasing::ServoEasingArray[]
ServoEasing *ServoEasing::ServoEasingArray[MAX_EASING_SERVOS];
/**
 * Used exclusively for *ForAllServos() functions. Is updated by write() or startEaseToD() function, to keep it synchronized.
 * Can contain degree values or microseconds but not units.
 * Use float since we want to support higher precision for degrees.
 */
float ServoEasing::ServoEasingNextPositionArray[MAX_EASING_SERVOS];

const char easeTypeLinear[] PROGMEM = "linear";
#if !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)
const char easeTypeQuadratic[] PROGMEM = "quadratic";
const char easeTypeCubic[] PROGMEM = "cubic";
const char easeTypeQuartic[] PROGMEM = "quartic";
const char easeTypePrecision[] PROGMEM = "precision";
const char easeTypeUser[] PROGMEM = "user";
const char easeTypeNotDefined[] PROGMEM = "";
const char easeTypeDummy[] PROGMEM = "dummy";
#  if !defined(DISABLE_COMPLEX_FUNCTIONS)
const char easeTypeSine[] PROGMEM = "sine";
const char easeTypeCircular[] PROGMEM = "circular";
const char easeTypeBack[] PROGMEM = "back";
const char easeTypeElastic[] PROGMEM = "elastic";
const char easeTypeBounce[] PROGMEM = "bounce";
#  endif
#endif // !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)

const char *const easeTypeStrings[] PROGMEM = { easeTypeLinear
#if !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)
        , easeTypeQuadratic, easeTypeCubic, easeTypeQuartic, easeTypeNotDefined, easeTypeNotDefined, easeTypeUser, easeTypeDummy,
#  if !defined(DISABLE_COMPLEX_FUNCTIONS)
        easeTypeSine, easeTypeCircular, easeTypeBack, easeTypeElastic, easeTypeBounce, easeTypePrecision
#  endif
#endif
        };

#if defined(USE_PCA9685_SERVO_EXPANDER)
//#define USE_SOFT_I2C_MASTER // Saves 2110 bytes program memory and 200 bytes RAM compared with Arduino Wire
#  if defined(USE_SOFT_I2C_MASTER)
#include "SoftI2CMasterConfig.h"
#include "SoftI2CMaster.h"
#  endif // defined(USE_SOFT_I2C_MASTER)

#  if !defined _BV
#  define _BV(bit) (1 << (bit))
#  endif

// Constructor with I2C address required
#if defined(USE_SOFT_I2C_MASTER)
ServoEasing::ServoEasing(uint8_t aPCA9685I2CAddress) : // @suppress("Class members should be properly initialized")
#else
ServoEasing::ServoEasing(uint8_t aPCA9685I2CAddress, TwoWire *aI2CClass) : // @suppress("Class members should be properly initialized")
#endif
        ServoEasing() // Initializes all common members
{
    mPCA9685I2CAddress = aPCA9685I2CAddress;
    mLastPCA9685Units = PCA9685_UNITS_INVALID;
#if !defined(USE_SOFT_I2C_MASTER)
    mI2CClass = aI2CClass;
#endif
#if defined(USE_SERVO_LIB)
    mServoIsConnectedToExpander = true; // overwrites the value set by ServoEasing()
#endif
}

void ServoEasing::I2CInit() {
// Initialize I2C
#if defined(USE_SOFT_I2C_MASTER)
    i2c_init(); // Initialize everything and check for bus lockup
#else
    mI2CClass->begin();
    mI2CClass->setClock(I2C_CLOCK_FREQUENCY); // .8 MHz - 1 MHz from datasheet does not work for my Arduino Nano, maybe because of parasitic breadboard capacities
#  if defined (ARDUINO_ARCH_AVR) // Other platforms do not have this new function
    mI2CClass->setWireTimeout(); // Sets default timeout of 25 ms.
#  endif
#endif
}
/**
 * Initialize I2C and software reset all PCA9685 expanders
 */
void ServoEasing::PCA9685Reset() {
    // Send software reset to expander(s)
#if defined(USE_SOFT_I2C_MASTER)
    i2c_start(PCA9685_GENERAL_CALL_ADDRESS << 1);
    i2c_write(PCA9685_SOFTWARE_RESET);
    i2c_stop();
#else
    mI2CClass->beginTransmission(PCA9685_GENERAL_CALL_ADDRESS);
    mI2CClass->write(PCA9685_SOFTWARE_RESET);
    mI2CClass->endTransmission();
#endif
}

/**
 * Internal function, common part of all PCA9685Init*() functions
 * Set expander to 20 ms period for 4096-part cycle and wait 2 milliseconds
 * This results in a resolution of 4.88 us per step.
 * @param aPrescaler        The prescaler can only be written in sleep mode
 * @param aUseExternalClock If true, switch to external clock input. This can only be reset by a software reset or a power cycle.
 */
void ServoEasing::_PCA9685InitWithPrescaler(uint8_t aPrescaler, bool aUseExternalClock) {
    I2CWriteByte(PCA9685_MODE1_REGISTER, _BV(PCA9685_MODE_1_SLEEP)); // go to sleep
    if (aUseExternalClock) {
        I2CWriteByte(PCA9685_MODE1_REGISTER, _BV(PCA9685_MODE1_EXTCLK) | _BV(PCA9685_MODE_1_SLEEP)); // switch to external clock input
    }
    I2CWriteByte(PCA9685_PRESCALE_REGISTER, aPrescaler); // set the prescaler
    I2CWriteByte(PCA9685_MODE1_REGISTER, _BV(PCA9685_MODE_1_AUTOINCREMENT)); // reset sleep and enable auto increment
    delay(2); // > 500 us according to datasheet
    // Restart the PWM channels, which were active before sleep, i.e. the servos attached before
    I2CWriteByte(PCA9685_MODE1_REGISTER, _BV(PCA9685_MODE_1_RESTART) | _BV(PCA9685_MODE_1_AUTOINCREMENT));
}

/**
 * Set expander to 20 ms period using PCA9685_ACTUAL_CLOCK_FREQUENCY, which is 25 MHz by default
 */
void ServoEasing::PCA9685Init() {
    _PCA9685InitWithPrescaler(PCA9685_PRESCALER_FOR_20_MS); // prescaler is computed at compile time
}

/**
 * Specify the actual internal PCA9685 clock frequency to get a correct 20 ms period.
 * 25 MHz is the default clock frequency of the PCA9685.
 * See https://github.com/adafruit/Adafruit-PWM-Servo-Driver-Library/blob/master/examples/oscillator/oscillator.ino
 * !!!This must be called AFTER the last attach, because PCA9685Init() is internally called at every attach!!!
 */
void ServoEasing::PCA9685Init(uint32_t aActualPCA9685ClockFrequencyHertz) {
    _PCA9685InitWithPrescaler(PCA9685_PRESCALER_FOR_CLOCK(aActualPCA9685ClockFrequencyHertz));
}

/**
 * Uses the external clock input. This can only be reset by a software reset or a power cycle.
 * !!!This must be called AFTER the last attach, because PCA9685Init() is internally called at every attach!!!
 */
void ServoEasing::PCA9685InitWithExternalClock(uint32_t aExternalClockFrequencyHertz) {
    _PCA9685InitWithPrescaler(PCA9685_PRESCALER_FOR_CLOCK(aExternalClockFrequencyHertz), true);
}

void ServoEasing::I2CWriteByte(uint8_t aAddress, uint8_t aData) {
#if defined(USE_SOFT_I2C_MASTER)
    i2c_start(mPCA9685I2CAddress << 1);
    i2c_write(aAddress);
    i2c_write(aData);
    i2c_stop();
#else
    mI2CClass->beginTransmission(mPCA9685I2CAddress);
    mI2CClass->write(aAddress);
    mI2CClass->write(aData);
#  if defined(LOCAL_DEBUG)
    uint8_t tWireReturnCode = mI2CClass->endTransmission();
    if (tWireReturnCode != 0) {
        // I have seen this at my ESP32 module :-( - but it is no buffer overflow.
        Serial.print((char) (tWireReturnCode + '0')); // Error enum i2c_err_t: I2C_ERROR_ACK = 2, I2C_ERROR_TIMEOUT = 3
    }
#  else
    mI2CClass->endTransmission();
#  endif
#endif
}

/**
 * @param aPWMValueAsUnits - The point in the 4096-part cycle, where the output goes OFF (LOW). On is fixed at 0.
 *      Useful values are from 111 (111.411 = 544 us) to 491 (491.52 = 2400 us)
 *      This results in an resolution of approximately 0.5 degree.
 *      4096 (PCA9685_FULL_OFF_VALUE) sets the full OFF bit, i.e. output signal is fully off
 */
void ServoEasing::setPWM(uint16_t aPWMOffValueAsUnits) {
#if defined(USE_SOFT_I2C_MASTER)
    i2c_start(mPCA9685I2CAddress << 1);
    i2c_write((PCA9685_FIRST_PWM_REGISTER + 2) + 4 * mServoPin);
    i2c_write(aPWMOffValueAsUnits);
    i2c_write(aPWMOffValueAsUnits >> 8);
    i2c_stop();
#else
    mI2CClass->beginTransmission(mPCA9685I2CAddress);
    // +2 since we we do set the OFF value and not the ON value, which is fixed at 0
    mI2CClass->write((PCA9685_FIRST_PWM_REGISTER + 2) + 4 * mServoPin); // 4 * mServoPin is the register offset
    mI2CClass->write(aPWMOffValueAsUnits);
    mI2CClass->write(aPWMOffValueAsUnits >> 8);
#  if defined(LOCAL_DEBUG) && !defined(ESP32)
    // The ESP32 I2C interferes with the Ticker / Timer library used.
    // Even with 100 kHz clock we have some dropouts / NAK's because of sending address again instead of first data.
    uint8_t tWireReturnCode = mI2CClass->endTransmission();
    if (tWireReturnCode != 0) {
        // If you end up here, maybe the second module is not attached?
        Serial.print((char) (tWireReturnCode + '0'));    // Error enum i2c_err_t: I2C_ERROR_ACK = 2, I2C_ERROR_TIMEOUT = 3
    }
#  else
    mI2CClass->endTransmission();
#  endif
#endif
}

/**
 * Here you can specify an on/start value for the pulse in order not to start all pulses at the same time.
 * Is used by _writeMicroseconds() with onValue as mServoPin * 233
 * Requires 550 us to send data => 8.8 ms for 16 Servos, 17.6 ms for 32 servos. => more than 2 expander boards
 * cannot be connected to one I2C bus, if all servos must be able to move simultaneously.
 * Resolution of 4.88 us per unit.
 * To switch the signal fully off, use setPWM(PCA9685_FULL_OFF_VALUE).
 */
void ServoEasing::setPWM(uint16_t aPWMOnStartValueAsUnits, uint16_t aPWMPulseDurationAsUnits) {
    /*
     * The counter runs from 0 to 4095, so the OFF value must wrap around too.
     * Otherwise, a value of 4096 or above sets the full OFF bit, which disables the output.
     * If OFF value is smaller than ON value, the pulse ends in the next period.
     */
    uint16_t tPWMOffValueAsUnits = (aPWMOnStartValueAsUnits + aPWMPulseDurationAsUnits) & 0x0FFF;

#if defined(USE_SOFT_I2C_MASTER)
    i2c_start(mPCA9685I2CAddress << 1);
    i2c_write((PCA9685_FIRST_PWM_REGISTER) + 4 * mServoPin);
    i2c_write(aPWMOnStartValueAsUnits);
    i2c_write(aPWMOnStartValueAsUnits >> 8);
    i2c_write(tPWMOffValueAsUnits);
    i2c_write(tPWMOffValueAsUnits >> 8);
    i2c_stop();
#else
    mI2CClass->beginTransmission(mPCA9685I2CAddress);
    mI2CClass->write((PCA9685_FIRST_PWM_REGISTER) + 4 * mServoPin);
    mI2CClass->write(aPWMOnStartValueAsUnits);
    mI2CClass->write(aPWMOnStartValueAsUnits >> 8);
    mI2CClass->write(tPWMOffValueAsUnits);
    mI2CClass->write(tPWMOffValueAsUnits >> 8);
#  if defined(LOCAL_DEBUG) && !defined(ESP32)
    // The ESP32 I2C interferes with the Ticker / Timer library used.
    // Even with 100 kHz clock we have some dropouts / NAK's because of sending address again instead of first data.
    uint8_t tWireReturnCode = mI2CClass->endTransmission();    // blocking call
    if (tWireReturnCode != 0) {
        // If you end up here, maybe the second module is not attached?
        Serial.print((char) (tWireReturnCode + '0'));    // Error enum i2c_err_t: I2C_ERROR_ACK = 2, I2C_ERROR_TIMEOUT = 3
    }
#  else
    mI2CClass->endTransmission();
#  endif
#endif
}



int ServoEasing::PCA9685UnitsToMicroseconds(int aPCA9685Units) {
    /*
     * 4096 units per 20 milliseconds => aPCA9685Units * 4.8828
     * (aPCA9685Units * 625) / 128 use int32_t to avoid overflow
     */
    return ((int32_t) aPCA9685Units * (SERVO_REFRESH_INTERVAL_MICROS / 32)) / (4096 / 32);
}

#endif // defined(USE_PCA9685_SERVO_EXPANDER)

/**
 * Constructor without I2C address
 * Is also called by the constructor with I2C address to initialize all common members
 * If available, the constructor of the base class Servo is called implicitly
 */
ServoEasing::ServoEasing() // @suppress("Class members should be properly initialized")
{
    // On an ESP8266 the members were NOT initialized to 0 :-(.
    mServoIndex = INVALID_SERVO; // not attached yet. Avoids that write() or detach() before attach() modify ServoEasingArray[0]
    mTrimMicroseconds = 0;
    mOperateServoReverse = false;
    mSpeed = START_EASE_TO_SPEED;
    mServoMoves = false;

    // Overwritten by attach(). Avoids division by 0 in MicrosecondsToDegree() if servo was never attached
    mServo0DegreeMicroseconds = DEFAULT_MICROSECONDS_FOR_0_DEGREE;
    mServo180DegreeMicroseconds = DEFAULT_MICROSECONDS_FOR_180_DEGREE;
    mLastTargetMicroseconds = DEFAULT_PULSE_WIDTH;

#if !defined(DISABLE_PAUSE_RESUME)
    mServoIsPaused = false;
#endif
#if defined(USE_PCA9685_SERVO_EXPANDER) && defined(USE_SERVO_LIB)
    mServoIsConnectedToExpander = false;
#endif
#if !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)
    mEasingType = EASE_LINEAR;
#  if defined(ENABLE_EASE_USER)
    mUserEaseInFunction = nullptr;
    mUserDataPointer = nullptr;
#  endif
#endif
    mTargetPositionReachedHandler = nullptr;

#if defined(ENABLE_MIN_AND_MAX_CONSTRAINTS)
    // initialize with some reasonable values
    mMinMicroseconds = DEFAULT_MICROSECONDS_FOR_0_DEGREE / 2;
    mMaxMicroseconds = DEFAULT_MICROSECONDS_FOR_180_DEGREE + DEFAULT_MICROSECONDS_FOR_0_DEGREE;
#endif

#if defined(MEASURE_SERVO_EASING_INTERRUPT_TIMING)
    pinMode(TIMING_OUTPUT_PIN, OUTPUT);
#endif
}

/**
 * Specify the microseconds values for 0 and 180 degree for the servo.
 * The values can be determined by the EndPositionsTest example.
 * @param   aPin    Pin number or port number of PCA9685 [0-15]
 *
 * If USE_LIGHTWEIGHT_SERVO_LIBRARY is enabled:
 *      Return 0/false if not pin 9 or 10 else return aPin
 * Else return servoIndex / internal channel number / INVALID_SERVO (255)
 */
uint8_t ServoEasing::attach(int aPin) {
    return attach(aPin, DEFAULT_MICROSECONDS_FOR_0_DEGREE, DEFAULT_MICROSECONDS_FOR_180_DEGREE, 0, 180);
}

// Here no units accepted, only microseconds!
uint8_t ServoEasing::attach(int aPin, int aMicrosecondsForServo0Degree, int aMicrosecondsForServo180Degree) {
    return attach(aPin, aMicrosecondsForServo0Degree, aMicrosecondsForServo180Degree, 0, 180);
}

/**
 * Combination of attach with initial write().
 */
uint8_t ServoEasing::attach(int aPin, int aInitialDegreeOrMicrosecond) {
    return attach(aPin, aInitialDegreeOrMicrosecond, DEFAULT_MICROSECONDS_FOR_0_DEGREE, DEFAULT_MICROSECONDS_FOR_180_DEGREE);
}

/**
 * Combination of attach with initial setTrim() and write().
 */
uint8_t ServoEasing::attachWithTrim(int aPin, int aTrimDegreeOrMicrosecond, int aInitialDegreeOrMicrosecond) {
    return attachWithTrim(aPin, aTrimDegreeOrMicrosecond, aInitialDegreeOrMicrosecond, DEFAULT_MICROSECONDS_FOR_0_DEGREE,
    DEFAULT_MICROSECONDS_FOR_180_DEGREE);
}

/**
 * Combination of attach with initial write().
 * Specify the start value written to the servo and the microseconds values for 0 and 180 degree for the servo.
 * The values can be determined by the EndPositionsTest example.
 * By modifying the microseconds* parameter values you can also provide an initial trim.
 * Initial trim is the behavior for mTrimMicroseconds == 0.
 */
uint8_t ServoEasing::attach(int aPin, int aInitialDegreeOrMicrosecond, int aMicrosecondsForServo0Degree,
        int aMicrosecondsForServo180Degree) {
    return attach(aPin, aInitialDegreeOrMicrosecond, aMicrosecondsForServo0Degree, aMicrosecondsForServo180Degree, 0, 180);
}

uint8_t ServoEasing::attachWithTrim(int aPin, int aTrimDegreeOrMicrosecond, int aInitialDegreeOrMicrosecond,
        int aMicrosecondsForServo0Degree, int aMicrosecondsForServo180Degree) {
    return attachWithTrim(aPin, aTrimDegreeOrMicrosecond, aInitialDegreeOrMicrosecond, aMicrosecondsForServo0Degree,
            aMicrosecondsForServo180Degree, 0, 180);
}

/**
 * The microseconds values at aServoLowDegree and aServoHighDegree are used to compute the microseconds values at 0 and 180 degrees
 * By modifying the Micoseconds* and *Degree parameter values you can also provide an initial trim and reverse.
 * Initial trim is the behavior for mTrimMicroseconds == 0.
 * This can be used e.g. to run the servo from virtual -90 to +90 degree (See TwoServos example).
 */
uint8_t ServoEasing::attach(int aPin, int aInitialDegreeOrMicrosecond, int aMicrosecondsForServoLowDegree,
        int aMicrosecondsForServoHighDegree, int aServoLowDegree, int aServoHighDegree) {
    uint8_t tReturnValue = attach(aPin, aMicrosecondsForServoLowDegree, aMicrosecondsForServoHighDegree, aServoLowDegree,
            aServoHighDegree);
    write(aInitialDegreeOrMicrosecond);
    return tReturnValue;
}

uint8_t ServoEasing::attachWithTrim(int aPin, int aTrimDegreeOrMicrosecond, int aInitialDegreeOrMicrosecond,
        int aMicrosecondsForServoLowDegree, int aMicrosecondsForServoHighDegree, int aServoLowDegree, int aServoHighDegree) {
    uint8_t tReturnValue = attach(aPin, aMicrosecondsForServoLowDegree, aMicrosecondsForServoHighDegree, aServoLowDegree,
            aServoHighDegree);
    /*
     * Trim value was reset by attach.
     * Do not write here, because we need conversion of aInitialDegreeOrMicrosecond, which is included in write() :-).
     */
    setTrim(aTrimDegreeOrMicrosecond, false);
    write(aInitialDegreeOrMicrosecond);
    return tReturnValue;
}

/**
 * Internal function, puts this servo into ServoEasingArray at the first free position and sets mServoIndex
 * If the servo is already in the array, it keeps its index
 * @return false if no free position was available, mServoIndex is INVALID_SERVO then
 */
bool ServoEasing::_insertIntoServoArray() {
    if (mServoIndex != INVALID_SERVO && ServoEasingArray[mServoIndex] == this) {
        return true; // already attached, keep index
    }

    mServoIndex = INVALID_SERVO; // flag indicating an invalid servo index
    for (uint_fast8_t tServoIndex = 0; tServoIndex < MAX_EASING_SERVOS; ++tServoIndex) {
        if (ServoEasingArray[tServoIndex] == nullptr) {
            ServoEasingArray[tServoIndex] = this;
            mServoIndex = tServoIndex;
            if (sServoArrayMaxIndex < tServoIndex) {
                sServoArrayMaxIndex = tServoIndex;
            }
            return true;
        }
    }
    return false;
}

/**
 * Like attach, but keep end position values, trim and reverse of last attach().
 * The servo is set to its position at the time of detach().
 * !!! Can only be used AFTER initial attach() and detach()!!!
 * Can be used to reverse / undo a detach() operation
 * @return  INVALID_SERVO (255) if no free position in ServoEasingArray was available
 *          Servo connected to PCA9685: servoIndex
 *          USE_LIGHTWEIGHT_SERVO_LIBRARY or Apollo3: pin number
 *          Else return value of Servo::attach()
 */
uint8_t ServoEasing::reattach() {
    if (!_insertIntoServoArray()) {
        return INVALID_SERVO;
    }
    uint8_t tReturnValue = mServoIndex;

#if defined(USE_PCA9685_SERVO_EXPANDER)
    mLastPCA9685Units = PCA9685_UNITS_INVALID; // force sending of position below
#endif

#if !defined(USE_PCA9685_SERVO_EXPANDER) || defined(USE_SERVO_LIB)
#  if defined(USE_PCA9685_SERVO_EXPANDER)
    if (!mServoIsConnectedToExpander)
#  endif
    {
        /*
         * Here servo is NOT connected to expander
         */
#  if defined(USE_LIGHTWEIGHT_SERVO_LIBRARY)
        checkAndInitLightweightServoPin(mServoPin);
        tReturnValue = mServoPin;
#  elif defined(ARDUINO_ARCH_APOLLO3)
        Servo::attach(mServoPin, MINIMUM_PULSE_WIDTH, MAXIMUM_PULSE_WIDTH);
        tReturnValue = mServoPin; // Sparkfun apollo3 Servo library has no return value for attach :-(
#  else
        tReturnValue = Servo::attach(mServoPin, MINIMUM_PULSE_WIDTH, MAXIMUM_PULSE_WIDTH);
#  endif
    }
#endif

    _writeMicroseconds(mLastTargetMicroseconds); // Start at the position at the time of detach()
    return tReturnValue;
}

/**
 * Attaches servo to pin and sets the servo timing parameters.
 * @param   aPin    Pin number or port number of PCA9685 [0-15]
 * @param   aMicrosecondsForServoLowDegree, aMicrosecondsForServoHighDegree no units accepted, only microseconds!
 * @param   aServoLowDegree can be negative. For this case an appropriate trim value is added, since this is the only way to handle negative values.
 * @param   aServoHighDegree    The degree value for the corresponding aMicrosecondsForServoHighDegree parameter.
 * @return  If USE_LIGHTWEIGHT_SERVO_LIBRARY is enabled:
 *             Return 0/false if not pin 9 or 10 else return aPin
 *         Else return servoIndex / internal channel number / INVALID_SERVO (255)
 */
uint8_t ServoEasing::attach(int aPin, int aMicrosecondsForServoLowDegree, int aMicrosecondsForServoHighDegree, int aServoLowDegree,
        int aServoHighDegree) {

#if defined(USE_LIGHTWEIGHT_SERVO_LIBRARY)
    if (
#  if defined(USE_PCA9685_SERVO_EXPANDER) && defined(USE_SERVO_LIB)
            !mServoIsConnectedToExpander &&
#  endif
            aPin != LIGHTWEIGHT_SERVO_CHANNEL_A_PIN && aPin != LIGHTWEIGHT_SERVO_CHANNEL_B_PIN) {
        return false; // fail fast :-)
    }
#endif

    /*
     * Reset trim and reverse
     */
    _setTrimMicroseconds(0); // Also reverts the shift of the constraints by the old trim
    mOperateServoReverse = false;

    /*
     * Get the 0 and 180 degree values.
     */
    int tMicrosecondsForServo0Degree = map(0, aServoLowDegree, aServoHighDegree, aMicrosecondsForServoLowDegree,
            aMicrosecondsForServoHighDegree);
    int tMicrosecondsForServo180Degree = map(180, aServoLowDegree, aServoHighDegree, aMicrosecondsForServoLowDegree,
            aMicrosecondsForServoHighDegree);

    mServoPin = aPin;
    // set microseconds
    mServo0DegreeMicroseconds = tMicrosecondsForServo0Degree;
    mServo180DegreeMicroseconds = tMicrosecondsForServo180Degree;

    /*
     * Now put this servo instance into list of servos
     * If a servo is attached twice, it keeps its servo index
     */
    _insertIntoServoArray();

#if defined(LOCAL_TRACE)
    Serial.print("Index=");
    Serial.print(mServoIndex);
    Serial.print(" pin=");
    Serial.print(mServoPin);
    Serial.print(" low=");
    Serial.print(aServoLowDegree);
    Serial.print('|');
    Serial.print(aMicrosecondsForServoLowDegree);
    Serial.print(" high=");
    Serial.print(aServoHighDegree);
    Serial.print('|');
    Serial.print(aMicrosecondsForServoHighDegree);
    Serial.print(' ');
    printStatic(&Serial);
#endif
    // This error value has priority over the regular return value from Servo::attach()
    if (mServoIndex == INVALID_SERVO) {
        return INVALID_SERVO;
    }

    mLastTargetMicroseconds = DEFAULT_PULSE_WIDTH; // The start value if we forget the initial write() after attach()

#if defined(USE_PCA9685_SERVO_EXPANDER)
    mLastPCA9685Units = PCA9685_UNITS_INVALID; // first write must always be sent
#  if defined(USE_SERVO_LIB)
    if (mServoIsConnectedToExpander) {
        if (!sI2CIsInitializedAndExpanderIsReset) {
            I2CInit();
            PCA9685Reset();
            sI2CIsInitializedAndExpanderIsReset = true; // do it only once
        }
        PCA9685Init(); // initialize at every attach is simpler but initializing once for every board would be sufficient.
        return mServoIndex;
    }
#  else
    if (mServoIndex == 0 && !sI2CIsInitializedAndExpanderIsReset) {
        I2CInit();          // init only once
        PCA9685Reset();     // reset only once
        sI2CIsInitializedAndExpanderIsReset = true; // do it only once
    }
    PCA9685Init(); // initialize at every attach is simpler but initializing once for every board would be sufficient.
    return mServoIndex;
#  endif
#endif // defined(USE_PCA9685_SERVO_EXPANDER)

#if !defined(USE_PCA9685_SERVO_EXPANDER) || defined(USE_SERVO_LIB)
    /*
     * Here servo is NOT connected to expander
     */
#  if defined(USE_LIGHTWEIGHT_SERVO_LIBRARY)
    return aPin;
#  else
    /*
     * Use standard arduino servo library
     * Call attach() of the underlying Servo library
     */
#    if defined(ARDUINO_ARCH_APOLLO3)
    Servo::attach(aPin, MINIMUM_PULSE_WIDTH, MAXIMUM_PULSE_WIDTH);
    return aPin; // Sparkfun apollo3 Servo library has no return value for attach :-(
#    else
    return Servo::attach(aPin, MINIMUM_PULSE_WIDTH, MAXIMUM_PULSE_WIDTH); // This starts generating pulses of DEFAULT_PULSE_WIDTH
#    endif // defined(ARDUINO_ARCH_APOLLO3)
#  endif // defined(USE_LIGHTWEIGHT_SERVO_LIBRARY)
#endif // defined(USE_SERVO_LIB)
}

/**
 * No servo signal is generated for a detached servo / the output is constant LOW. Therefore, it is not blocked and can be moved manually.
 * Mark a detached servo by setting mServoIndex to INVALID_SERVO and mark it in the array by setting the object pointer to nullptr.
 * The next attach() or reattach() then uses this nullptr pointer position and thus gets the index of the former detached one.
 */
void ServoEasing::detach() {
    if (mServoIndex != INVALID_SERVO) { // check if attached
        ServoEasingArray[mServoIndex] = nullptr;
        // If servo with highest index in array was detached, we need to find new sServoArrayMaxIndex
        while (ServoEasingArray[sServoArrayMaxIndex] == nullptr && sServoArrayMaxIndex > 0) {
            sServoArrayMaxIndex--;
        }

#if defined(USE_PCA9685_SERVO_EXPANDER)
#  if defined(USE_SERVO_LIB)
        if (mServoIsConnectedToExpander) {
            setPWM(PCA9685_FULL_OFF_VALUE); // set signal fully off. 0 is not sufficient, since ON register is mServoPin * 233 and not 0
            mLastPCA9685Units = PCA9685_UNITS_INVALID;
        } else {
#    if defined(USE_LIGHTWEIGHT_SERVO_LIBRARY)
        deinitLightweightServoPin(mServoPin); // disable output and change to input
#    else
        Servo::detach();
#    endif
        }
#  else
        setPWM(PCA9685_FULL_OFF_VALUE); // set signal fully off. 0 is not sufficient, since ON register is mServoPin * 233 and not 0
        mLastPCA9685Units = PCA9685_UNITS_INVALID;
#  endif // defined(USE_SERVO_LIB)

#else
#  if defined(USE_LIGHTWEIGHT_SERVO_LIBRARY)
        deinitLightweightServoPin(mServoPin);
#  else
        Servo::detach();
#  endif
#endif // defined(USE_PCA9685_SERVO_EXPANDER)
    }
    mServoMoves = false; // safety net to enable right update handling if accidentally called
    mServoIndex = INVALID_SERVO;
}

/**
 * @note Reverse means, that values for 180 and 0 degrees are replaced by: reverseValue = mServo180DegreeMicroseconds - (originalValue - mServo0DegreeMicroseconds)
 * Be careful, if you specify different end values than 0 and 180 degree, it may not behave, as you expect.
 * For this case, better use the attach function with 5 parameter.
 * This flag is only used at _writeMicroseconds()
 */
void ServoEasing::setReverseOperation(bool aOperateServoReverse) {
    mOperateServoReverse = aOperateServoReverse;
}

uint_fast16_t ServoEasing::getSpeed() {
    return mSpeed;
}

void ServoEasing::setSpeed(uint_fast16_t aDegreesPerSecond) {
    mSpeed = aDegreesPerSecond;
}

/**
 * @param aTrimDegreeOrMicrosecond This trim value is always added to the degree/microseconds value requested
 *                 Values from -360 to 360 are degree, others are microseconds.
 *                 Use _setTrimMicroseconds() for smaller microseconds values.
 * @param aDoWrite If true, apply value directly to servo by calling _writeMicroseconds() using mLastTargetMicroseconds
 *                 This shows the effect of the trim as a servo movement
 *                 If false, no internal value e.g. ServoEasingNextPositionArray or mLastTargetMicroseconds is updated!
 */
void ServoEasing::setTrim(int aTrimDegreeOrMicrosecond, bool aDoWrite) {
    int tTrimMicroseconds = aTrimDegreeOrMicrosecond;
#if !defined(DISABLE_MICROS_AS_DEGREE_PARAMETER)
    if (aTrimDegreeOrMicrosecond >= -THRESHOLD_VALUE_FOR_INTERPRETING_VALUE_AS_MICROSECONDS
            && aTrimDegreeOrMicrosecond <= THRESHOLD_VALUE_FOR_INTERPRETING_VALUE_AS_MICROSECONDS)
#endif
    {
        // Trim is a difference, so no offset for 0 degree is required. Works for negative values too.
        tTrimMicroseconds = ((int32_t) aTrimDegreeOrMicrosecond
                * (int32_t) (mServo180DegreeMicroseconds - mServo0DegreeMicroseconds)) / 180;
    }
    _setTrimMicroseconds(tTrimMicroseconds, aDoWrite);
}

/**
 * @param aTrimMicroseconds This trim value is always added to the degree/microseconds value requested
 * @param aDoWrite see setTrim()
 * @note mTrimMicroseconds is exclusively added by applyTrimAndReverseToTargetMicroseconds()
 */
void ServoEasing::_setTrimMicroseconds(int aTrimMicroseconds, bool aDoWrite) {
#if defined(LOCAL_DEBUG)
    Serial.print(F("Set trim to "));
    Serial.println(aTrimMicroseconds);
#endif
#if defined(ENABLE_MIN_AND_MAX_CONSTRAINTS)
    /*
     * Constraints are checked before trim is added, so shift them by the change of trim.
     * This way the physical limits of the servo stay the same.
     */
    int tTrimDelta = aTrimMicroseconds - mTrimMicroseconds;
    mMaxMicroseconds -= tTrimDelta;
    mMinMicroseconds -= tTrimDelta;
#endif
    mTrimMicroseconds = aTrimMicroseconds;

    if (aDoWrite) {
#if defined(USE_PCA9685_SERVO_EXPANDER)
        mLastPCA9685Units = PCA9685_UNITS_INVALID;
#endif
        _writeMicroseconds(mLastTargetMicroseconds);
    }
}

#if defined(ENABLE_MIN_AND_MAX_CONSTRAINTS)
/**
 * Internal function for setMinConstraint() and setMaxConstraint()
 * @return true if parameter is a degree value and servo was reversed by attach(),
 *         i.e. 0 degree has more microseconds than 180 degree.
 *         Then the maximum degree is the minimum microseconds value and vice versa.
 */
bool ServoEasing::_isDegreeOfReversedServo(int aDegreeOrMicrosecond) {
#if defined(DISABLE_MICROS_AS_DEGREE_PARAMETER)
    (void) aDegreeOrMicrosecond; // Parameter is always degree
#else
    if (aDegreeOrMicrosecond > THRESHOLD_VALUE_FOR_INTERPRETING_VALUE_AS_MICROSECONDS) {
        return false; // Parameter is microseconds
    }
#endif
    return mServo0DegreeMicroseconds > mServo180DegreeMicroseconds;
}

/**
 * Must be called after attach(), because attach() sets the mapping of degree to microseconds.
 * Value is the same as used for write(), i.e. without trim and reverse applied.
 */
void ServoEasing::setMaxConstraint(int aMaxDegreeOrMicrosecond) {
    int tMicroseconds = DegreeOrMicrosecondToMicroseconds(aMaxDegreeOrMicrosecond);
    if (_isDegreeOfReversedServo(aMaxDegreeOrMicrosecond)) {
        mMinMicroseconds = tMicroseconds;
    } else {
        mMaxMicroseconds = tMicroseconds;
    }
}

/**
 * Must be called after attach(), see setMaxConstraint()
 */
void ServoEasing::setMinConstraint(int aMinDegreeOrMicrosecond) {
    int tMicroseconds = DegreeOrMicrosecondToMicroseconds(aMinDegreeOrMicrosecond);
    if (_isDegreeOfReversedServo(aMinDegreeOrMicrosecond)) {
        mMaxMicroseconds = tMicroseconds;
    } else {
        mMinMicroseconds = tMicroseconds;
    }
}
/**
 * Values are the same as used for write(), i.e. without trim and reverse applied.
 * If trim is changed afterwards, the physical limits stay the same.
 */
void ServoEasing::setMinMaxConstraint(int aMinDegreeOrMicrosecond, int aMaxDegreeOrMicrosecond) {
    int tMinMicroseconds = DegreeOrMicrosecondToMicroseconds(aMinDegreeOrMicrosecond);
    int tMaxMicroseconds = DegreeOrMicrosecondToMicroseconds(aMaxDegreeOrMicrosecond);
    if (tMinMicroseconds > tMaxMicroseconds) {
        // Servo was reversed by attach(), i.e. 0 degree has more microseconds than 180 degree
        int tSwap = tMinMicroseconds;
        tMinMicroseconds = tMaxMicroseconds;
        tMaxMicroseconds = tSwap;
    }
    mMinMicroseconds = tMinMicroseconds;
    mMaxMicroseconds = tMaxMicroseconds;
}
#endif

#if !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)
void ServoEasing::setEasingType(uint_fast8_t aEasingType) {
    mEasingType = aEasingType;
}

uint_fast8_t ServoEasing::getEasingType() {
    return (mEasingType);
}

#  if defined(ENABLE_EASE_USER)
void ServoEasing::registerUserEaseInFunction(float (*aUserEaseInFunction)(float aFactorOfTimeCompletion, void *aUserDataPointer),
        void *aUserDataPointer) {
    mUserEaseInFunction = aUserEaseInFunction;
    mUserDataPointer = aUserDataPointer;
}
void ServoEasing::setUserDataPointer(void *aUserDataPointer) {
    mUserDataPointer = aUserDataPointer;
}
#  endif
#endif // !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)

/**
 * Tested value of 400 for my PCA9685 expander 10/25 (was effectively 382 us / - 2 %, maybe due to deviation of internal clock frequency)
 * @param aTargetDegreeOrMicrosecond treat values less than THRESHOLD_VALUE_FOR_INTERPRETING_VALUE_AS_MICROSECONDS (360) as angles in degrees, others are handled as microseconds
 */
void ServoEasing::write(int aTargetDegreeOrMicrosecond) {
#if defined(LOCAL_TRACE)
    Serial.print(F("write "));
    Serial.print(aTargetDegreeOrMicrosecond);
    Serial.print(F(" | "));
#endif
    /*
     * Check for valid initialization of servo.
     */
    if (mServoIndex == INVALID_SERVO) {
#if defined(LOCAL_TRACE)
        Serial.print(F("Error: detached servo"));
#endif
        return;
    }
    ServoEasingNextPositionArray[mServoIndex] = aTargetDegreeOrMicrosecond;
    _writeMicroseconds(DegreeOrMicrosecondToMicroseconds(aTargetDegreeOrMicrosecond));
}

void ServoEasing::write(float aTargetDegreeOrMicrosecond) {
#if defined(LOCAL_TRACE)
    Serial.print(F("write "));
    Serial.print(aTargetDegreeOrMicrosecond);
    Serial.print(F(" | "));
#endif
    /*
     * Check for valid initialization of servo.
     */
    if (mServoIndex == INVALID_SERVO) {
#if defined(LOCAL_TRACE)
        Serial.print(F("Error: detached servo"));
#endif
        return;
    }
    ServoEasingNextPositionArray[mServoIndex] = aTargetDegreeOrMicrosecond;
    _writeMicroseconds(DegreeOrMicrosecondToMicroseconds(aTargetDegreeOrMicrosecond));
}

#if defined(USE_PCA9685_SERVO_EXPANDER)
/**
 * Only used by _writeMicroseconds to avoid unnecessary I2C transfers
 * @param aMicroseconds
 * @return PCA9685Units = aMicroseconds / 4.8828
 */
int ServoEasing::MicrosecondsToPCA9685Units(int aMicroseconds) {
    /*
     * 4096 units per 20 milliseconds => aMicroseconds / 4.8828
     */
    return ((4096L * aMicroseconds) / SERVO_REFRESH_INTERVAL_MICROS);
}
#endif

/**
 * Internal function
 * Before sending the value to the underlying Servo library, trim and reverse is applied
 */
void ServoEasing::_writeMicroseconds(int aTargetMicroseconds) {
    /*
     * Check for valid initialization of servo.
     */
    if (mServoIndex == INVALID_SERVO) {
#if defined(LOCAL_TRACE)
        Serial.print(F("Error: detached servo"));
#endif
        return;
    }
#if defined(ENABLE_MIN_AND_MAX_CONSTRAINTS)
    if (aTargetMicroseconds > mMaxMicroseconds) {
#if defined(LOCAL_TRACE)
        Serial.print(aTargetMicroseconds);
        Serial.print(F(" > "));
        Serial.print(mMaxMicroseconds);
        Serial.print(F(" | "));
#endif
        aTargetMicroseconds = mMaxMicroseconds;
    } else if (aTargetMicroseconds < mMinMicroseconds) {
#if defined(LOCAL_TRACE)
        Serial.print(aTargetMicroseconds);
        Serial.print(F(" < "));
        Serial.print(mMinMicroseconds);
        Serial.print(F(" | "));
#endif
        aTargetMicroseconds = mMinMicroseconds;
    }
#endif
    mLastTargetMicroseconds = aTargetMicroseconds;

#if defined(LOCAL_TRACE)
    Serial.print(mServoIndex);
    Serial.print('/');
    Serial.print(mServoPin);
    Serial.print(F(" us="));
    Serial.print(aTargetMicroseconds);
    if (mTrimMicroseconds != 0) {
        Serial.print(" +trim=");
        Serial.print(aTargetMicroseconds + mTrimMicroseconds);
    }
#endif // TRACE

    /*
     * Apply trim
     */
    aTargetMicroseconds = applyTrimAndReverseToTargetMicroseconds(aTargetMicroseconds);

#if defined(PRINT_FOR_SERIAL_PLOTTER) && !defined(LOCAL_TRACE)
    Serial.print(' '); // leading separator to separate multiple servo values
    Serial.print(aTargetMicroseconds);
#endif

#if defined(USE_PCA9685_SERVO_EXPANDER)
#  if defined(LOCAL_TRACE)
    // For each pin show PWM on value used below
    Serial.print(F(" s="));
    Serial.print(mServoPin * ((4096 - (DEFAULT_PCA9685_UNITS_FOR_180_DEGREE + 100)) / 15)); // mServoPin * 233, same as used for setPWM() below
#  endif
#  if defined(USE_SERVO_LIB)
    if (mServoIsConnectedToExpander) {
        // Avoid unnecessary I2C transfers (550 us each)
        uint16_t tPCA9685Units = MicrosecondsToPCA9685Units(aTargetMicroseconds);
        if (mLastPCA9685Units != (uint16_t) tPCA9685Units) {
            mLastPCA9685Units = tPCA9685Units;
            setPWM(mServoPin * ((4096 - (DEFAULT_PCA9685_UNITS_FOR_180_DEGREE + 100)) / 15), tPCA9685Units); // mServoPin * 233
        }
    } else {
#    if defined(USE_LIGHTWEIGHT_SERVO_LIBRARY)
        writeMicrosecondsLightweightServoPin(aTargetMicroseconds, mServoPin); // The ...Servo() variant without "Pin" exists only for ATmega328
#    else
        Servo::writeMicroseconds(aTargetMicroseconds); // requires 7 us
#    endif
    }
#  else // USE_SERVO_LIB
    /*
     * Distribute the servo start time over the 20 ms period.
     * Unexpectedly this even saves 20 bytes Flash for an ATmega328P
     */
    // Avoid unnecessary I2C transfers (550 us each)
    uint16_t tPCA9685Units = MicrosecondsToPCA9685Units(aTargetMicroseconds);
#  if defined(LOCAL_TRACE)
    Serial.print(F(" u="));
    Serial.print(tPCA9685Units);
#  endif
    if (mLastPCA9685Units != (uint16_t) tPCA9685Units) {
        mLastPCA9685Units = tPCA9685Units;
        setPWM(mServoPin * ((4096 - (DEFAULT_PCA9685_UNITS_FOR_180_DEGREE + 100)) / 15), tPCA9685Units); // mServoPin * 233
    }
#  endif

#else
#  if defined(USE_LIGHTWEIGHT_SERVO_LIBRARY)
    writeMicrosecondsLightweightServoPin(aTargetMicroseconds, mServoPin);
#  else
    Servo::writeMicroseconds(aTargetMicroseconds); // requires 7 us on Uno
#  endif
#endif

#if defined(LOCAL_TRACE) && !defined(PRINT_FOR_SERIAL_PLOTTER)
    Serial.println(); // no newline here, if serial plotter output is requested
#endif
}

/**
 * Used to convert e.g. mLastTargetMicroseconds back to degree
 * @param aMicroseconds Always microseconds, also for servos connected to a PCA9685 (since version 4.0.0)
 * @return Degree, rounded to the nearest integer. Works also for negative degrees
 *         and for servos reversed by attach(), i.e. 0 degree has more microseconds than 180 degree.
 * Do not use map function, because it does no rounding
 */
int ServoEasing::MicrosecondsToDegree(int aMicroseconds) {
    /*
     * Formula for microseconds:
     * (aMicroseconds - mServo0DegreeMicroseconds) * 180 / (mServo180DegreeMicroseconds - mServo0DegreeMicroseconds)
     */
    int32_t tResult = (int32_t) (aMicroseconds - mServo0DegreeMicroseconds) * 180; // remove zero degree offset
    int tMicrosecondsFor180Degree = mServo180DegreeMicroseconds - mServo0DegreeMicroseconds; // 1856 for default values

    if (tMicrosecondsFor180Degree < 0) {
        // Servo is reversed by attach(). Change both signs, this does not change the quotient
        tMicrosecondsFor180Degree = -tMicrosecondsFor180Degree;
        tResult = -tResult;
    }

    /*
     * Add or subtract 1/2 degree for rounding, because integer division always truncates towards 0
     */
    if (tResult >= 0) {
        tResult += tMicrosecondsFor180Degree / 2;
    } else {
        tResult -= tMicrosecondsFor180Degree / 2;
    }
    return tResult / tMicrosecondsFor180Degree;
}

/**
 * We have around 10 us per degree
 * Used to convert (external) provided degree values to internal microseconds
 * For degree parameter, return map(aDegreeOrMicrosecond, 0, 180, mServo0DegreeMicroseconds, mServo180DegreeMicroseconds);
 */
int ServoEasing::DegreeOrMicrosecondToMicroseconds(int aDegreeOrMicrosecond) {
#if defined(DISABLE_MICROS_AS_DEGREE_PARAMETER)
    // Only degrees allowed here
    return ((int32_t) (aDegreeOrMicrosecond * (int32_t) (mServo180DegreeMicroseconds - mServo0DegreeMicroseconds))
            / 180) + mServo0DegreeMicroseconds;
#else // defined(DISABLE_MICROS_AS_DEGREE_PARAMETER)
    if (aDegreeOrMicrosecond <= THRESHOLD_VALUE_FOR_INTERPRETING_VALUE_AS_MICROSECONDS) {
        /*
         * Here aDegreeOrMicrosecond contains degree
         */
//        return map(aDegreeOrMicrosecond, 0, 180, mServo0DegreeMicroseconds, mServo180DegreeMicroseconds);
        // This is equivalent, because we know 0 and 180, and saves 20 bytes program space and is faster :-)
        return ((int32_t) (aDegreeOrMicrosecond * (int32_t) (mServo180DegreeMicroseconds - mServo0DegreeMicroseconds)) / 180L)
                + mServo0DegreeMicroseconds;
    } else {
        /*
         * Here aDegreeOrMicrosecond contains microseconds
         */
        return aDegreeOrMicrosecond; // return microseconds here
    }
#endif // defined(DISABLE_MICROS_AS_DEGREE_PARAMETER)
}

// Old deprecated function definitions, no conversion of units any more
int ServoEasing::MicrosecondsOrUnitsToDegree(int aMicroseconds) {
    return MicrosecondsToDegree(aMicroseconds);
}
int ServoEasing::DegreeOrMicrosecondToMicrosecondsOrUnits(int aDegreeOrMicrosecond) {
    return DegreeOrMicrosecondToMicroseconds(aDegreeOrMicrosecond);
}

int ServoEasing::DegreeOrMicrosecondToMicroseconds(float aDegreeOrMicrosecond) {
#if defined(DISABLE_MICROS_AS_DEGREE_PARAMETER)
    return ((int32_t) (aDegreeOrMicrosecond * ((float) (mServo180DegreeMicroseconds - mServo0DegreeMicroseconds))))
            / 180 + mServo0DegreeMicroseconds; // return microseconds here
#else
    if (aDegreeOrMicrosecond <= THRESHOLD_VALUE_FOR_INTERPRETING_VALUE_AS_MICROSECONDS) {
        /*
         * Here aDegreeOrMicrosecond contains degree
         */
        return ((int32_t) (aDegreeOrMicrosecond * ((float) (mServo180DegreeMicroseconds - mServo0DegreeMicroseconds)))) / 180
                + mServo0DegreeMicroseconds; // return microseconds here

    } else {
        /*
         * Here aDegreeOrMicrosecond contains microseconds
         */
        return aDegreeOrMicrosecond; // return microseconds here
    }
#endif // defined(DISABLE_MICROS_AS_DEGREE_PARAMETER)
}

/**
 * Mainly for testing, since trim and reverse are applied at each write.
 */
int ServoEasing::DegreeToMicrosecondsWithTrimAndReverse(int aDegree) {
    return applyTrimAndReverseToTargetMicroseconds(DegreeOrMicrosecondToMicroseconds(aDegree));
}

void ServoEasing::easeTo(int aTargetDegreeOrMicrosecond) {
    easeTo(aTargetDegreeOrMicrosecond, mSpeed);
}

void ServoEasing::easeTo(float aTargetDegreeOrMicrosecond) {
    easeTo(aTargetDegreeOrMicrosecond, mSpeed);
}

/**
 * Internal function, common part of the blocking easeTo() and easeToD() functions
 * Blocking wait without interrupt, until movement has finished
 */
void ServoEasing::_updateUntilStopped() {
    bool tStopped;
    do {
        // First do the delay, then check for update, since we are called directly after start and there is nothing to move yet
        delay(SERVO_REFRESH_INTERVAL_MILLIS); // 20 ms
#if defined(PRINT_FOR_SERIAL_PLOTTER)
        tStopped = updateAllServos(); // Update all servos in order to always create a complete plotter data set
#else
        tStopped = update();
#endif
    } while (!tStopped);
}

/**
 * Blocking move without interrupt
 * @param aTargetDegreeOrMicrosecond  Values up to THRESHOLD_VALUE_FOR_INTERPRETING_VALUE_AS_MICROSECONDS (360) are degree, others are microseconds
 * @param aDegreesPerSecond     Can range from 1 to the physically maximum value of 450
 */
void ServoEasing::easeTo(int aTargetDegreeOrMicrosecond, uint_fast16_t aDegreesPerSecond) {
    startEaseTo(aTargetDegreeOrMicrosecond, aDegreesPerSecond, DO_NOT_START_UPDATE_BY_INTERRUPT); // no interrupts
    _updateUntilStopped();
}

void ServoEasing::easeTo(float aTargetDegreeOrMicrosecond, uint_fast16_t aDegreesPerSecond) {
    startEaseTo(aTargetDegreeOrMicrosecond, aDegreesPerSecond, DO_NOT_START_UPDATE_BY_INTERRUPT); // no interrupts
    _updateUntilStopped();
}

/**
 * Blocking move without interrupt, using duration instead of speed
 * @param aMillisForMove    Duration of the move in milliseconds
 */
void ServoEasing::easeToD(int aTargetDegreeOrMicrosecond, uint32_t aMillisForMove) {
    startEaseToD(aTargetDegreeOrMicrosecond, aMillisForMove, DO_NOT_START_UPDATE_BY_INTERRUPT); // no interrupts
    _updateUntilStopped();
}

void ServoEasing::easeToD(float aTargetDegreeOrMicrosecond, uint32_t aMillisForMove) {
    startEaseToD(aTargetDegreeOrMicrosecond, aMillisForMove, DO_NOT_START_UPDATE_BY_INTERRUPT); // no interrupts
    _updateUntilStopped();
}

bool ServoEasing::setEaseTo(unsigned int aTargetDegreeOrMicrosecond) {
    return startEaseTo((int) aTargetDegreeOrMicrosecond, mSpeed, DO_NOT_START_UPDATE_BY_INTERRUPT);
}

bool ServoEasing::setEaseTo(int aTargetDegreeOrMicrosecond) {
    return startEaseTo(aTargetDegreeOrMicrosecond, mSpeed, DO_NOT_START_UPDATE_BY_INTERRUPT);
}

bool ServoEasing::setEaseTo(float aTargetDegreeOrMicrosecond) {
    return startEaseTo(aTargetDegreeOrMicrosecond, mSpeed, DO_NOT_START_UPDATE_BY_INTERRUPT);
}

/**
 * Sets easing parameter, but does not start interrupt
 * @return false if servo was still moving
 */
bool ServoEasing::setEaseTo(int aTargetDegreeOrMicrosecond, uint_fast16_t aDegreesPerSecond) {
    return startEaseTo(aTargetDegreeOrMicrosecond, aDegreesPerSecond, DO_NOT_START_UPDATE_BY_INTERRUPT);
}

bool ServoEasing::setEaseTo(float aTargetDegreeOrMicrosecond, uint_fast16_t aDegreesPerSecond) {
    return startEaseTo(aTargetDegreeOrMicrosecond, aDegreesPerSecond, DO_NOT_START_UPDATE_BY_INTERRUPT);
}

/**
 * Starts interrupt for update()
 */
bool ServoEasing::startEaseTo(unsigned int aTargetDegreeOrMicrosecond) {
    return startEaseTo((int) aTargetDegreeOrMicrosecond, mSpeed, START_UPDATE_BY_INTERRUPT);
}
bool ServoEasing::startEaseTo(int aTargetDegreeOrMicrosecond) {
    return startEaseTo(aTargetDegreeOrMicrosecond, mSpeed, START_UPDATE_BY_INTERRUPT);
}

bool ServoEasing::startEaseTo(float aTargetDegreeOrMicrosecond) {
    return startEaseTo(aTargetDegreeOrMicrosecond, mSpeed, START_UPDATE_BY_INTERRUPT);
}

bool ServoEasing::startEaseTo(unsigned int aTargetDegreeOrMicrosecond, uint_fast16_t aDegreesPerSecond,
        bool aStartUpdateByInterrupt) {
    return startEaseTo((int) aTargetDegreeOrMicrosecond, aDegreesPerSecond, aStartUpdateByInterrupt);
}

/**
 * Internal function, common part of the startEaseTo() functions
 * Computes the duration as integer, with "less" precision
 * and handles CALL_STYLE_BOUNCING_OUT_IN flag, which requires double time
 * @return Duration of move in milliseconds, to be used for startEaseToD()
 */
uint32_t ServoEasing::_computeMillisForCompleteMove(int aTargetDegreeOrMicrosecond, uint_fast16_t aDegreesPerSecond) {
    /*
     * Avoid division by 0 below
     */
    if (aDegreesPerSecond == 0) {
#if defined(LOCAL_DEBUG)
        Serial.println(F("Speed is 0 -> set to 1"));
#endif
        aDegreesPerSecond = 1;
    }

    /*
     * Get / convert target degree for computation of duration
     */
    int tTargetDegree = aTargetDegreeOrMicrosecond; // no conversion required for DISABLE_MICROS_AS_DEGREE_PARAMETER
#if !defined(DISABLE_MICROS_AS_DEGREE_PARAMETER)
    if (aTargetDegreeOrMicrosecond > THRESHOLD_VALUE_FOR_INTERPRETING_VALUE_AS_MICROSECONDS) {
        tTargetDegree = MicrosecondsToDegree(aTargetDegreeOrMicrosecond);
    }
#endif

    int tCurrentDegree = MicrosecondsToDegree(mLastTargetMicroseconds);

    uint32_t tMillisForCompleteMove = (abs(tTargetDegree - tCurrentDegree) * (long) MILLIS_IN_ONE_SECOND) / aDegreesPerSecond; // (long) saves 28 bytes :-)

#if !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)
    // bouncing has double movement, so take double time
    if ((mEasingType & CALL_STYLE_MASK) == CALL_STYLE_BOUNCING_OUT_IN) {
        tMillisForCompleteMove *= 2;
    }
#endif

    return tMillisForCompleteMove;
}

/**
 * Computes the duration of the move from the speed and calls startEaseToD()
 * @return false if servo was still moving
 */
bool ServoEasing::startEaseTo(int aTargetDegreeOrMicrosecond, uint_fast16_t aDegreesPerSecond, bool aStartUpdateByInterrupt) {
    return startEaseToD(aTargetDegreeOrMicrosecond, _computeMillisForCompleteMove(aTargetDegreeOrMicrosecond, aDegreesPerSecond),
            aStartUpdateByInterrupt);
}

bool ServoEasing::startEaseTo(float aTargetDegreeOrMicrosecond, uint_fast16_t aDegreesPerSecond, bool aStartUpdateByInterrupt) {
    // Integer precision is sufficient for the duration, the target position itself is still passed as float
    return startEaseToD(aTargetDegreeOrMicrosecond,
            _computeMillisForCompleteMove((int) aTargetDegreeOrMicrosecond, aDegreesPerSecond), aStartUpdateByInterrupt);
}

/**
 * Sets easing parameter, but does not start
 * @return false if servo was still moving
 */
bool ServoEasing::setEaseToD(unsigned int aTargetDegreeOrMicrosecond, uint32_t aMillisForMove) {
    return startEaseToD((int) aTargetDegreeOrMicrosecond, aMillisForMove, DO_NOT_START_UPDATE_BY_INTERRUPT);
}

bool ServoEasing::setEaseToD(int aTargetDegreeOrMicrosecond, uint32_t aMillisForMove) {
    return startEaseToD(aTargetDegreeOrMicrosecond, aMillisForMove, DO_NOT_START_UPDATE_BY_INTERRUPT);
}

bool ServoEasing::setEaseToD(float aTargetDegreeOrMicrosecond, uint32_t aMillisForMove) {
    return startEaseToD(aTargetDegreeOrMicrosecond, aMillisForMove, DO_NOT_START_UPDATE_BY_INTERRUPT);
}

/**
 * stay at the position for aMillisToWait
 * Used as delay for callback
 * Does not change ServoEasingNextPositionArray
 */
bool ServoEasing::noMovement(uint_fast16_t aMillisToWait) {
    return _startEaseToDMicroseconds(mLastTargetMicroseconds, aMillisToWait, START_UPDATE_BY_INTERRUPT);
}

bool ServoEasing::startEaseToD(unsigned int aDegreeOrMicrosecond, uint32_t aMillisForMove, bool aStartUpdateByInterrupt) {
    return startEaseToD((int) aDegreeOrMicrosecond, aMillisForMove, aStartUpdateByInterrupt);
}

/**
 * Internal function, common part of all startEaseToD() functions and noMovement()
 * @param aEndMicroseconds Always microseconds, no degree, without trim and reverse applied
 * @return false if servo was still moving
 */
bool ServoEasing::_startEaseToDMicroseconds(int aEndMicroseconds, uint32_t aMillisForMove, bool aStartUpdateByInterrupt) {
    /*
     * Check for valid initialization of servo.
     */
    if (mServoIndex == INVALID_SERVO) {
#if defined(LOCAL_TRACE)
        Serial.println(F("Error: detached servo"));
#endif
        return true;
    }

#if !defined(DISABLE_PAUSE_RESUME)
    mServoIsPaused = true; // Block update before changing values below
    __asm__ __volatile__ ("" ::: "memory");
    // All values above must be written to block update()
#endif
    int tCurrentMicroseconds = mLastTargetMicroseconds;
    mStartMicroseconds = tCurrentMicroseconds;
    mEndMicroseconds = aEndMicroseconds;
    mDeltaMicroseconds = aEndMicroseconds - tCurrentMicroseconds;
    mMillisForCompleteMove = aMillisForMove;

#if !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)
    if ((mEasingType & CALL_STYLE_MASK) == CALL_STYLE_BOUNCING_OUT_IN) {
        // bouncing has same end position as start position
        mEndMicroseconds = tCurrentMicroseconds;
    }
#endif

    mMillisAtStartMove = millis();

#if defined(LOCAL_TRACE) || defined(LOCAL_DEBUG)
    printDynamic(&Serial);
#endif

    bool tReturnValue = !mServoMoves;

    // Set after printDynamic() to see the values
    mServoMoves = true;
#if !defined(DISABLE_PAUSE_RESUME)
    __asm__ __volatile__ ("" ::: "memory");
    // All values above must be written before update() is unblocked
    mServoIsPaused = false;
#endif
    if (aStartUpdateByInterrupt && !sInterruptsAreActive) {
        enableServoEasingInterrupt();
    }

    return tReturnValue;
}
/**
 * Sets up all the values required for a smooth move to new value
 * Lower level function with time instead of speed parameter
 * @return false if servo was still moving
 */
bool ServoEasing::startEaseToD(int aDegreeOrMicrosecond, uint32_t aMillisForMove, bool aStartUpdateByInterrupt) {
    int tEndMicroseconds = mLastTargetMicroseconds; // Dummy move and detached servo: stay at current position
    if (mServoIndex != INVALID_SERVO
#if !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)
            && mEasingType != EASE_DUMMY_MOVE
#endif
    ) {
        // write the position also to ServoEasingNextPositionArray
        ServoEasingNextPositionArray[mServoIndex] = aDegreeOrMicrosecond;
        tEndMicroseconds = DegreeOrMicrosecondToMicroseconds(aDegreeOrMicrosecond);
    }
    return _startEaseToDMicroseconds(tEndMicroseconds, aMillisForMove, aStartUpdateByInterrupt);
}

bool ServoEasing::startEaseToD(float aDegreeOrMicrosecond, uint32_t aMillisForMove, bool aStartUpdateByInterrupt) {
    int tEndMicroseconds = mLastTargetMicroseconds; // Dummy move and detached servo: stay at current position
    if (mServoIndex != INVALID_SERVO
#if !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)
            && mEasingType != EASE_DUMMY_MOVE
#endif
    ) {
        // write the position also to ServoEasingNextPositionArray
        ServoEasingNextPositionArray[mServoIndex] = aDegreeOrMicrosecond;
        tEndMicroseconds = DegreeOrMicrosecondToMicroseconds(aDegreeOrMicrosecond);
    }
    return _startEaseToDMicroseconds(tEndMicroseconds, aMillisForMove, aStartUpdateByInterrupt);
}

/**
 * This stops the servo at any position.
 */
void ServoEasing::stop() {
    mServoMoves = false;
#if !defined(ENABLE_EXTERNAL_SERVO_TIMER_HANDLER)
    if (!isOneServoMoving()) {
        // disable interrupt only if all servos stopped. This enables independent movements of servos with one interrupt handler.
        disableServoEasingInterrupt(); // For external handler, this must also be able to be managed externally
    }
#endif
}

void ServoEasing::pause() {
#if !defined(DISABLE_PAUSE_RESUME)
    if (!mServoIsPaused) {
        mMillisAtStopMove = millis();
        mServoIsPaused = true;
    }
#endif
}

void ServoEasing::resumeWithInterrupts() {
    resumeWithoutInterrupts();
    enableServoEasingInterrupt();
}

void ServoEasing::resumeWithoutInterrupts() {
#if !defined(DISABLE_PAUSE_RESUME)
    // Adjust only if paused, otherwise a stale mMillisAtStopMove from a former pause() would shift the start time.
    if (mServoIsPaused) {
        mMillisAtStartMove += millis() - mMillisAtStopMove; // adjust the start time in order to continue the position of the pause() command.
        mServoIsPaused = false;
    }
#endif
}

void ServoEasing::setTargetPositionReachedHandler(void (*aTargetPositionReachedHandler)(ServoEasing*)) {
    mTargetPositionReachedHandler = aTargetPositionReachedHandler;
}

/**
 * @return true if endAngle was reached / servo stopped
 */
#if defined(PROVIDE_ONLY_LINEAR_MOVEMENT)
bool ServoEasing::update() {

    if (!mServoMoves) {
        return true;
    }

#if !defined(DISABLE_PAUSE_RESUME)
    if (mServoIsPaused) {
        return false; // do not really move but still request next update
    }
#endif

    uint32_t tMillisSinceStart = millis() - mMillisAtStartMove;
    if (tMillisSinceStart >= mMillisForCompleteMove) {
        // end of time reached -> write end position and return true
        _writeMicroseconds(mEndMicroseconds);
        mServoMoves = false;
        if(mTargetPositionReachedHandler != nullptr){
            // Call end callback function
            mTargetPositionReachedHandler(this);
        }
        return !mServoMoves; // mServoMoves may be changed by callback handler
    }
    /*
     * Use faster non float arithmetic
     * Linear movement: new position is: start position + total delta * (millis_done / millis_total aka "percentage of completion")
     * 40 us to compute
     */
    int_fast16_t tNewMicroseconds = mStartMicroseconds
    + ((mDeltaMicroseconds * (int32_t) tMillisSinceStart) / (int32_t) mMillisForCompleteMove);
    /*
     * Write new position only if changed
     */
    if (tNewMicroseconds != mLastTargetMicroseconds) {
        _writeMicroseconds(tNewMicroseconds);
    }
    return false;
}

#else // PROVIDE_ONLY_LINEAR_MOVEMENT
bool ServoEasing::update() {

#if defined(LOCAL_TRACE)
//        Serial.print('u');
#endif

    if (!mServoMoves) {
#  if defined(PRINT_FOR_SERIAL_PLOTTER)
        // call it always for serial plotter to output one servo value
        _writeMicroseconds(mLastTargetMicroseconds);
#  endif
        return true;
    }

#if !defined(DISABLE_PAUSE_RESUME)
    if (mServoIsPaused) {
        return false; // do not really move but still request next update
    }
#endif

#if defined(LOCAL_TRACE)
//        Serial.print('p');
#endif

    uint32_t tMillisSinceStart = millis() - mMillisAtStartMove;
    if (tMillisSinceStart >= mMillisForCompleteMove) {
        // end of time reached -> write end position and return true
        _writeMicroseconds(mEndMicroseconds);
        mServoMoves = false;
        if (mTargetPositionReachedHandler != nullptr) {
            // Call end callback function
            mTargetPositionReachedHandler(this);
        }
        return !mServoMoves; // mServoMoves may be changed by callback handler
    }

    int tNewMicroseconds;
    if (mEasingType == EASE_LINEAR) {
        /*
         * Use faster non float arithmetic
         * Linear movement: new position is: start position + total delta * (millis_done / millis_total aka "percentage of completion")
         * 40 us to compute
         * Cast to int32 required for mMillisForCompleteMove for 32 bit platforms, otherwise we divide signed by unsigned. Thanks to drifkind.
         */
        tNewMicroseconds = mStartMicroseconds
                + ((mDeltaMicroseconds * (int32_t) tMillisSinceStart) / (int32_t) mMillisForCompleteMove);
    } else {
        /*
         * Non linear movement -> use floats
         * Compute tPercentageOfCompletion - from 0.0 to 1.0
         * The expected result of easing function is from 0.0 to 1.0
         * or from EASE_FUNCTION_MICROSECONDS_INDICATOR_OFFSET for direct microseconds result
         */
        float tFactorOfTimeCompletion = (float) tMillisSinceStart / (float) mMillisForCompleteMove;
        float tFactorOfMovementCompletion = 0.0;

        uint_fast8_t tCallStyle = mEasingType & CALL_STYLE_MASK; // Values are CALL_STYLE_DIRECT, CALL_STYLE_OUT, CALL_STYLE_IN_OUT, CALL_STYLE_BOUNCING_OUT_IN

        if (tCallStyle == CALL_STYLE_DIRECT) { // CALL_STYLE_IN
            // Use IN function direct: Call with PercentageOfCompletion | 0.0 to 1.0. FactorOfMovementCompletion is returnValue (from 0.0 to 1.0)
            tFactorOfMovementCompletion = callEasingFunction(tFactorOfTimeCompletion);

        } else if (tCallStyle == CALL_STYLE_OUT) {
            // Use IN function to generate OUT function: Call with (1 - PercentageOfCompletion) | 1.0 to 0.0. FactorOfMovementCompletion = (1 - returnValue)
            tFactorOfMovementCompletion = 1.0 - (callEasingFunction(1.0 - tFactorOfTimeCompletion));

        } else {
            if (tFactorOfTimeCompletion <= 0.5) {
                if (tCallStyle == CALL_STYLE_IN_OUT) {
                    // In the first half, call with (2 * PercentageOfCompletion) | 0.0 to 1.0. FactorOfMovementCompletion = (0.5 * returnValue)
                    tFactorOfMovementCompletion = 0.5 * (callEasingFunction(2.0 * tFactorOfTimeCompletion));
                }
                if (tCallStyle == CALL_STYLE_BOUNCING_OUT_IN) {
                    // In the first half, call with (1 - (2 * PercentageOfCompletion)) | 1.0 to 0.0. FactorOfMovementCompletion = (1 - returnValue) -> call OUT 2 times faster.
                    tFactorOfMovementCompletion = 1.0 - (callEasingFunction(1.0 - (2.0 * tFactorOfTimeCompletion)));
                }
            } else {
                if (tCallStyle == CALL_STYLE_IN_OUT) {
                    // In the second half, call with (2 - (2 * PercentageOfCompletion)) | 1.0 to 0.0. FactorOfMovementCompletion = ( 1- (0.5 * returnValue))
                    tFactorOfMovementCompletion = 1.0 - (0.5 * (callEasingFunction(2.0 - (2.0 * tFactorOfTimeCompletion))));
                }
                if (tCallStyle == CALL_STYLE_BOUNCING_OUT_IN) {
                    // In the second half, call with ((2 * PercentageOfCompletion) - 1) | 0.0 to 1.0. FactorOfMovementCompletion = (1- returnValue) -> call OUT 2 times faster and backwards.
                    tFactorOfMovementCompletion = 1.0 - callEasingFunction((2.0 * tFactorOfTimeCompletion) - 1.0);
                }
            }
        }

#if defined(LOCAL_TRACE)
        Serial.print(F("FactorOfTimeCompletion="));
        Serial.print(tFactorOfTimeCompletion);
        Serial.print(F(" FactorOfMovementCompletion="));
        Serial.println(tFactorOfMovementCompletion);
#endif

#if defined(ENABLE_EASE_USER) || defined(ENABLE_EASE_PRECISION) // Only these two types returns microseconds yet
        // Threshold of 400 corresponds to around -14 degree
        if (tFactorOfMovementCompletion >= EASE_FUNCTION_MICROSECONDS_INDICATOR_OFFSET) {
            // Here we have called an easing function, which returns microseconds instead of the factor of completion (0.0 to 1.0)
            tNewMicroseconds = tFactorOfMovementCompletion; // get the microseconds delivered by the function
        } else
#endif
#if defined(ENABLE_EASE_USER)
        // check for degree values from -180 to 180 (tFactorOfMovementCompletion from 20 to 380)
        if (tFactorOfMovementCompletion >= EASE_FUNCTION_DEGREE_THRESHOLD) {
            // Here we have called an easing function, which returns degree instead of the factor of completion (0.0 to 1.0)
            tNewMicroseconds = DegreeOrMicrosecondToMicroseconds(
                    (float) (tFactorOfMovementCompletion - EASE_FUNCTION_DEGREE_INDICATOR_OFFSET));
        } else
#endif
        {
            int tDeltaMicroseconds = mDeltaMicroseconds * tFactorOfMovementCompletion; // having this as int value saves float operations
            tNewMicroseconds = mStartMicroseconds + tDeltaMicroseconds;
        }
    }

#  if defined(PRINT_FOR_SERIAL_PLOTTER)
    // call it always for serial plotter
    _writeMicroseconds(tNewMicroseconds);
#  else
    /*
     * Write new position only if changed
     */
    if (tNewMicroseconds != mLastTargetMicroseconds) {
        _writeMicroseconds(tNewMicroseconds);
    }
#  endif
    return false;
}

float ServoEasing::callEasingFunction(float aFactorOfTimeCompletion) {
    uint_fast8_t tEasingType = mEasingType & EASE_TYPE_MASK;

    switch (tEasingType) {

#  if defined(ENABLE_EASE_USER)
    case EASE_USER_DIRECT:
        if (mUserEaseInFunction != nullptr) {
            return mUserEaseInFunction(aFactorOfTimeCompletion, mUserDataPointer);
        } else {
            return 0.0;
        }
#  endif

#  if defined(ENABLE_EASE_QUADRATIC)
    case EASE_QUADRATIC_IN:
        return QuadraticEaseIn(aFactorOfTimeCompletion);
#  endif
#  if defined(ENABLE_EASE_CUBIC)
    case EASE_CUBIC_IN:
        return CubicEaseIn(aFactorOfTimeCompletion);
#  endif
#  if defined(ENABLE_EASE_QUARTIC)
    case EASE_QUARTIC_IN:
        return QuarticEaseIn(aFactorOfTimeCompletion);
#  endif

#  if defined(ENABLE_EASE_SINE)
    case EASE_SINE_IN:
        return SineEaseIn(aFactorOfTimeCompletion);
#  endif
#  if defined(ENABLE_EASE_CIRCULAR)
    case EASE_CIRCULAR_IN:
        return CircularEaseIn(aFactorOfTimeCompletion);
#  endif
#  if defined(ENABLE_EASE_BACK)
    case EASE_BACK_IN:
        return BackEaseIn(aFactorOfTimeCompletion);
#  endif
#  if defined(ENABLE_EASE_ELASTIC)
    case EASE_ELASTIC_IN:
        return ElasticEaseIn(aFactorOfTimeCompletion);
#  endif
#  if defined(ENABLE_EASE_BOUNCE)
    case EASE_BOUNCE_OUT:
        return EaseOutBounce(aFactorOfTimeCompletion);
#  endif
#  if defined(ENABLE_EASE_PRECISION)
    case EASE_PRECISION_IN:
        return LinearWithQuadraticBounce(aFactorOfTimeCompletion);
#  endif
    default:
        return 0.0;
    }
}

#endif //PROVIDE_ONLY_LINEAR_MOVEMENT

/**
 * Test if servo is moving yet.
 */
bool ServoEasing::isMoving() {
#if defined(ESP8266)
    yield();
#elif defined(ESP32)
//    esp_task_wdt_reset();
//    yield(); // taskYIELD() and yield() sometimes helps, but this is not deterministic :-(. Allow context switch for the ticker task to run
#endif
    return mServoMoves;
}

/**
 * The recommended test if at least one servo is moving yet.
 */
bool ServoEasing::areInterruptsActive() {
#if defined(ESP8266)
    yield();
#elif defined(ESP32)
//    esp_task_wdt_reset();
//    yield(); // Allow context switch for the ticker task to run
#endif
    return sInterruptsAreActive;
}

/**
 * Call yield here (actually only for ESP8266), so the user do not need to care for it in long running loops.
 * yield() will only allow higher priority tasks to run.
 * yield() is dangerous for ESP32, since the timer is detached AFTER mServoMoves is set to false in handleServoTimerInterrupt().
 * Then one core may check mServoMoves and start a new move with initializing the timer, and then the timer gets detached by handleServoTimerInterrupt()
 * which leads to an error: CORRUPT HEAP: Bad head at ...
 */
bool ServoEasing::isMovingAndCallYield() {
    return isMoving();
}

int ServoEasing::getCurrentAngle() {
    return MicrosecondsToDegree(mLastTargetMicroseconds);
}
// To be compatible to Servo library
int ServoEasing::read() {
    return getCurrentAngle();
}

int ServoEasing::getCurrentMicroseconds() {
    return mLastTargetMicroseconds;
}
// To be compatible to Servo library
int ServoEasing::readMicroseconds() {
    return getCurrentMicroseconds();
}

int ServoEasing::getEndMicroseconds() {
    return mEndMicroseconds;
}

/**
 * Not used internally
 */
int ServoEasing::getEndMicrosecondsWithTrim() {
    return mEndMicroseconds + mTrimMicroseconds;
}

int ServoEasing::getDeltaMicroseconds() {
    return mDeltaMicroseconds;
}

uint32_t ServoEasing::getMillisForCompleteMove() {
    return mMillisForCompleteMove;
}

/**
 * Do a printDynamic() and a printStatic()
 * @param aSerial The Print object on which to write, for Arduino you can use &Serial.
 * @param doExtendedOutput Print also microseconds values for degrees.
 */
void ServoEasing::print(Print *aSerial, bool doExtendedOutput) {
    printDynamic(aSerial, doExtendedOutput);
    printStatic(aSerial);
}

/**
 * @param aSerial The Print object on which to write, for Arduino you can use &Serial.
 * @param aEasingType If no name is available for this type, its number is printed instead.
 */
void ServoEasing::printEasingType(Print *aSerial, uint_fast8_t aEasingType) {
    uint_fast8_t tEasingTypeIndex = aEasingType & EASE_TYPE_MASK;

    // The size of easeTypeStrings depends on PROVIDE_ONLY_LINEAR_MOVEMENT and DISABLE_COMPLEX_FUNCTIONS
    if (tEasingTypeIndex >= (sizeof(easeTypeStrings) / sizeof(easeTypeStrings[0]))) {
        aSerial->print(tEasingTypeIndex);
    } else {
#  if defined(__AVR__)
        const char *tEaseTypeStringPtr = (const char*) pgm_read_word(&easeTypeStrings[tEasingTypeIndex]);
        aSerial->print((const __FlashStringHelper*) (tEaseTypeStringPtr));
#  else
        aSerial->print(easeTypeStrings[tEasingTypeIndex]);
#  endif
    }

    uint_fast8_t tEasingTypeCallStyle = aEasingType & CALL_STYLE_MASK;
    if (tEasingTypeCallStyle == CALL_STYLE_IN) {
        aSerial->print(F("_in"));
    } else if (tEasingTypeCallStyle == CALL_STYLE_OUT) {
        aSerial->print(F("_out"));
    } else if (tEasingTypeCallStyle == CALL_STYLE_IN_OUT) {
        aSerial->print(F("_in_out"));
    } else {
        aSerial->print(F("_bouncing_out_in")); // CALL_STYLE_BOUNCING_OUT_IN
    }
}

int ServoEasing::applyTrimAndReverseToTargetMicroseconds(int aTargetMicroseconds) {
    aTargetMicroseconds += mTrimMicroseconds;
    /*
     * Reverse applied, values for 0 to 180 are swapped if reverse.
     * This is the only place mOperateServoReverse and mTrimMicroseconds are evaluated.
     */
    if (mOperateServoReverse) {
        aTargetMicroseconds = mServo180DegreeMicroseconds - (aTargetMicroseconds - mServo0DegreeMicroseconds);
    }
    return aTargetMicroseconds;
}

/**
 * Prints values which may change from move to move.
 * @param aSerial The Print object on which to write, for Arduino you can use &Serial.
 * @param doExtendedOutput Print also microseconds values for degrees.
 */
void ServoEasing::printDynamic(Print *aSerial, bool doExtendedOutput) {
// pin is static but it is required for identifying the servo
    aSerial->print(mServoIndex);
    aSerial->print('/');
    aSerial->print(mServoPin);
    aSerial->print(F(": "));

    aSerial->print(MicrosecondsToDegree(mLastTargetMicroseconds));
    if (doExtendedOutput) {
        aSerial->print('|');
        aSerial->print(applyTrimAndReverseToTargetMicroseconds(mLastTargetMicroseconds));
    }

    aSerial->print(F(" -> "));
    aSerial->print(MicrosecondsToDegree(mEndMicroseconds));
    if (doExtendedOutput) {
        aSerial->print('|');
        aSerial->print(applyTrimAndReverseToTargetMicroseconds(mEndMicroseconds));
    }

    aSerial->print(F(" = "));
    aSerial->print(MicrosecondsToDegree(mDeltaMicroseconds + mServo0DegreeMicroseconds));
    if (doExtendedOutput) {
        aSerial->print('|');
        aSerial->print(mDeltaMicroseconds);
    }

    aSerial->print(F(" in "));
    aSerial->print(mMillisForCompleteMove);
    aSerial->print(F(" ms"));

    aSerial->print(F(" with speed="));
    aSerial->print(mSpeed);

#if !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)
    aSerial->print(F(" and easingType=0x"));
    aSerial->print(mEasingType, HEX);
    aSerial->print('|');
    printEasingType(aSerial, mEasingType);
#endif

    if (doExtendedOutput) {
        aSerial->print(F(" MillisAtStartMove="));
        aSerial->print(mMillisAtStartMove);
    }

    aSerial->println();
}

/**
 * Prints values which normally does NOT change from move to move.
 * @param aSerial The Print object on which to write, for Arduino. You can use &Serial.
 */
void ServoEasing::printStatic(Print *aSerial) {

    aSerial->print(F("0="));
    aSerial->print(mServo0DegreeMicroseconds);
    aSerial->print(F(" 180="));
    aSerial->print(mServo180DegreeMicroseconds);

    aSerial->print(F(" trim="));
    aSerial->print(MicrosecondsToDegree(mTrimMicroseconds + mServo0DegreeMicroseconds));
    aSerial->print('|');
    aSerial->print(mTrimMicroseconds);

    aSerial->print(F(" reverse="));
    aSerial->print(mOperateServoReverse);

#if defined(USE_PCA9685_SERVO_EXPANDER)
    aSerial->print(F(" PCA9685I2CAddress=0x"));
    aSerial->print(mPCA9685I2CAddress, HEX);
#if !defined(USE_SOFT_I2C_MASTER)
    aSerial->print(F(" &Wire=0x"));
    aSerial->print((uintptr_t) mI2CClass, HEX);
#endif

#  if defined(USE_SERVO_LIB)
    aSerial->print(F(" at expander="));
    aSerial->print(mServoIsConnectedToExpander);
#  endif
#endif

    aSerial->print(F(" callback=0x"));
    aSerial->print((uintptr_t) mTargetPositionReachedHandler, HEX);

    aSerial->print(F(" MAX_EASING_SERVOS="));
    aSerial->print(MAX_EASING_SERVOS);

    aSerial->print(F(" this=0x"));
    aSerial->println((uintptr_t) this, HEX);
}

void ServoEasing::printExtra(Print *aSerial) {
    aSerial->print(F("ServoArrayMaxIndex="));
    aSerial->print(sServoArrayMaxIndex);
    aSerial->print(F(" InterruptsAreActive="));
    aSerial->println(sInterruptsAreActive);
}

/**
 * Clips the unsigned degree value and handles unsigned underflow.
 * @return 0 if aDegreeToClip >= 218 and 180 if 180 <= aDegreeToClip < 218
 */
int clipDegreeSpecial(uint_fast8_t aDegreeToClip) {
    if (aDegreeToClip <= 180) {
        return aDegreeToClip;
    }
    if (aDegreeToClip < 218) {
        return 180;
    }
    return 0;
}

/**
 * Update all servos from list and check if all servos have stopped.
 * Guarded by an macro in order to be able to overwrite it, e.g. for synchronizing with NeoPixel updates,
 * which otherwise leads to servo twitching. See QuadrupedNeoPixel.hpp of QuadrupedControl example.
 * We have (at least on Uno, Nano etc.) 100 us before the next servo period starts.
 * See also setTimer1InterruptMarginMicros();
 */
#if !defined(ENABLE_EXTERNAL_SERVO_TIMER_HANDLER)
#  if defined(STM32F1xx) && STM32_CORE_VERSION_MAJOR == 1 &&  STM32_CORE_VERSION_MINOR <= 8 // for "Generic STM32F1 series" from STM32 Boards from STM32 cores of Arduino Board manager
void handleServoTimerInterrupt(HardwareTimer *aDummy __attribute__((unused))) // changed in stm32duino 1.9 - 5/2020
#  else
void handleServoTimerInterrupt()
#  endif
{
#  if defined(USE_PCA9685_SERVO_EXPANDER)
// Otherwise it will hang forever in I2C transfer
#    if !defined(ARDUINO_ARCH_MBED)
    interrupts();
#    endif
#  endif
    if (updateAllServos()) {
        // disable interrupt only if all servos stopped. This enables independent movements of servos with this interrupt handler.
        disableServoEasingInterrupt();
    }
}
#endif // !defined(ENABLE_EXTERNAL_SERVO_TIMER_HANDLER)

#if defined(OCR1B)
/**
 * To have more time for overwritten interrupt routine to handle its task.
 */
void setTimer1InterruptMarginMicros(uint16_t aInterruptMarginMicros) {
    // Generate interrupt aInterruptMarginMicros us before a new servo period starts
    OCR1B = ((clockCyclesPerMicrosecond() * (SERVO_REFRESH_INTERVAL_MICROS - aInterruptMarginMicros)) / 8);
}
#endif

// The eclipse formatter has problems with // comments in undefined code blocks
// !!! Must be without trailing comment and closed by @formatter:on
// @formatter:off
/**
 * Timer1 is used for the Arduino Servo library.
 * To have non blocking easing functions its unused channel B is used to generate an interrupt 100 us before the end of the 20 ms Arduino Servo refresh period.
 * This interrupt then updates all servo values for the next refresh period.
 * First interrupt is triggered not directly, but after 20 ms, since we are often called here at the time of the last interrupt of the preceding servo move.
 */
void enableServoEasingInterrupt() {
#if defined(LOCAL_TRACE)
    Serial.println(F("enableServoEasingInterrupt"));
#endif
#if defined(__AVR__)
#  if defined(__AVR_ATmega1280__) || defined(__AVR_ATmega2560__)
#    if defined(USE_PCA9685_SERVO_EXPANDER) && !defined(USE_SERVO_LIB)
// set timer 5 to 20 ms, since the servo library does not do this for us
    TCCR5A = _BV(WGM51);// FastPWM Mode mode TOP (20 ms) determined by ICR5
    TCCR5B = _BV(WGM53) | _BV(WGM52) | _BV(CS51);// set prescaler to 8, FastPWM mode mode bits WGM53 + WGM52
    ICR5 = (F_CPU / 8) / SERVO_REFRESH_FREQUENCY; // 40000 - set period to 50 Hz / 20 ms
#    endif

    /*
     * TIMER5_COMPA_vect is used by the Servo library, so use TIMER5_COMPC_vect for ServoEasing.
     * If USE_LIGHTWEIGHT_SERVO_LIBRARY is enabled, the interrupt time is determined by servo pulse setting for pin 44
     * Calling of enableServoEasingInterrupt() disconnects pin 44 to avoid a wrong servo signal
     */
    TIFR5 = _BV(OCF5C);     // clear pending interrupt by writing a 1. Do not use |= which would clear also other pending flags e.g. used by Servo library
    TIMSK5 |= _BV(OCIE5C);  // enable the output compare C interrupt
#    if defined(USE_LIGHTWEIGHT_SERVO_LIBRARY)
    // disable output on pin 44 to avoid a wrong servo signal by setting OCR5C
    DDRL &= ~(_BV(DDL5));
    TCCR5A &= ~(_BV(COM5C1));
#    endif
    OCR5C = ((clockCyclesPerMicrosecond() * (SERVO_REFRESH_INTERVAL_MICROS - 100)) / 8); // Generate interrupt 100 us before a new servo period starts

#  elif defined(__AVR_ATmega4808__) || defined(__AVR_ATmega4809__) || defined(__AVR_ATtiny3217__) // Thinary Nano Every with MegaCoreX, Uno WiFi Rev 2, Nano Every, Tiny Core 32 Dev Board
    // For MegaTinyCore:
    // TCB1 is used by Tone()
    // TCB2 is used by Servo, but we cannot hijack the ISR, so we must use a dedicated timer for the 20 ms interrupt
    // TCB3 is used by millis()
    // Must use TCA0, since TCBx have only prescaler %2. Use single (16bit) mode, because it seems to be easier :-)
    TCA0.SINGLE.CTRLD = 0; // Single mode - required at least for MegaTinyCore
    TCA0.SINGLE.CTRLB = TCA_SINGLE_WGMODE_NORMAL_gc;                        // Normal mode, top = PER
    TCA0.SINGLE.PER =  (((F_CPU / 1000000) * SERVO_REFRESH_INTERVAL_MICROS) / 8); // 40000 at 16 MHz
    TCA0.SINGLE.CTRLA = TCA_SINGLE_CLKSEL_DIV8_gc | TCA_SINGLE_ENABLE_bm;   // set prescaler to 8 and enable timer
    TCA0.SINGLE.INTCTRL = TCA_SINGLE_OVF_bm;                                // Enable overflow interrupt

#  if defined(MEGACOREX) && defined(USE_TIMERB2)
#error It seems, that not the Megacore Servo library, but an Arduino Servo library is taken for compile, which will lead to errors. You must update MEGACOREX to >= 1.1.1 or remove the Arduino Servo library to fix this.
#  endif
#  elif defined(TCCR1B) && defined(TIFR1) // Uno, Nano etc.
    /*
     * Standard AVR
     * Use timer 1, together with the servo library, which uses the output compare A interrupt.
     * Therefore we use the output compare B interrupt and generate an interrupt 100 microseconds,
     * before a new servo period starts. This leaves the first servo signals undisturbed.
     */
#    if defined(USE_PCA9685_SERVO_EXPANDER) && !defined(USE_SERVO_LIB)
//    // set timer 1 to 20 ms, since the servo library or lightweight_servo library does not do this for us
    TCCR1A = _BV(WGM11);     // FastPWM Mode mode TOP (20 ms) determined by ICR1
    TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);     // set prescaler to 8, FastPWM mode mode bits WGM13 + WGM12
    ICR1 = (F_CPU / 8) / SERVO_REFRESH_FREQUENCY; // 40000 - set period to 50 Hz / 20 ms
#    endif

    TIFR1 = _BV(OCF1B);     // clear pending interrupt by writing a 1. Do not use |= which would clear also other pending flags e.g. used by Servo library
    TIMSK1 |= _BV(OCIE1B);    // enable the output compare B interrupt used by ServoEasing
    /*
     * Misuse the "Input Capture Noise Canceler Bit" as a flag, that signals that interrupts for ServoEasing are enabled again.
     * It is required if disableServoEasingInterrupt() is suppressed e.g. by an overwritten handleServoTimerInterrupt() function
     * because the servo interrupt is used to synchronize e.g. NeoPixel updates.
     */
    TCCR1B |= _BV(ICNC1);
#    if !defined(USE_LIGHTWEIGHT_SERVO_LIBRARY)
    OCR1B = ((clockCyclesPerMicrosecond() * (SERVO_REFRESH_INTERVAL_MICROS - 100)) / 8); // Generate interrupt 100 us before a new servo period starts
#    endif

#  else
#error "This AVR CPU is not supported by ServoEasing"
#  endif

#elif defined(ESP8266) || defined(ESP32)
    if(ServoEasing::sInterruptsAreActive) {
        Timer20ms.detach();     // otherwise the ESP32 kernel at least will crash and reboot
    }
    // The callback is called by a RTOS task not an ISR, which allows us to have the callback without the IRAM attribute
    Timer20ms.attach_ms(SERVO_REFRESH_INTERVAL_MILLIS, handleServoTimerInterrupt);

// BluePill in 2 flavors
#elif defined(STM32F1xx)   // for "STMicroelectronics:stm32" from STM32 Boards from STM32 cores of Arduino Board manager
    Timer20ms.setMode(LL_TIM_CHANNEL_CH1, TIMER_OUTPUT_COMPARE, NC);    // used for generating only interrupts, no pin specified
    Timer20ms.setOverflow(SERVO_REFRESH_INTERVAL_MICROS, MICROSEC_FORMAT);    // microsecond period
    Timer20ms.attachInterrupt(handleServoTimerInterrupt);               // this sets update interrupt enable
    Timer20ms.resume();     // Start or resume HardwareTimer: all channels are resumed, interrupts are enabled if necessary

#elif defined(__STM32F1__)  // for "stm32duino:STM32F1 Generic STM32F103C series" from STM32F1 Boards (Roger Clark STM32duino.com)
    Timer20ms.setMode(TIMER_CH1, TIMER_OUTPUT_COMPARE);
    Timer20ms.setPeriod(SERVO_REFRESH_INTERVAL_MICROS);   // 20000 microsecond period
    Timer20ms.attachInterrupt(TIMER_CH1, handleServoTimerInterrupt);
    Timer20ms.refresh();    // Set the timer's count to 0 and update the prescaler and overflow values.

#elif defined(__SAM3X8E__)  // Arduino DUE
    pmc_set_writeprotect(false);
    pmc_enable_periph_clk(ID_TC_FOR_20_MS_TIMER);
    NVIC_ClearPendingIRQ(IRQn_FOR_20_MS_TIMER);
    NVIC_EnableIRQ(IRQn_FOR_20_MS_TIMER);

    // TIMER_CLOCK3 is MCK/32. MCK is 84MHz Set up the Timer in waveform mode which creates a PWM in UP mode with automatic trigger on RC Compare
    TC_Configure(TC_FOR_20_MS_TIMER, CHANNEL_FOR_20_MS_TIMER, TC_CMR_TCCLKS_TIMER_CLOCK3 | TC_CMR_WAVE | TC_CMR_WAVSEL_UP_RC);
    TC_SetRC(TC_FOR_20_MS_TIMER, CHANNEL_FOR_20_MS_TIMER, (F_CPU / 32) / SERVO_REFRESH_FREQUENCY); // =52500 -> 20ms

    TC_Start(TC_FOR_20_MS_TIMER, CHANNEL_FOR_20_MS_TIMER); // Enables the timer clock stopped by TC_Configure() and performs a software reset to start the counting

    // Enable the RC Compare Interrupt
    TC_FOR_20_MS_TIMER->TC_CHANNEL[CHANNEL_FOR_20_MS_TIMER].TC_IER = TC_IER_CPCS;
    // Disable all others
    TC_FOR_20_MS_TIMER->TC_CHANNEL[CHANNEL_FOR_20_MS_TIMER].TC_IDR = ~TC_IER_CPCS;

#elif defined(ARDUINO_ARCH_SAMD)
    // Servo uses timer 4 and we use timer 5. therefore we cannot change clock source to 32 kHz.

    TcCount16 *TC = (TcCount16*) TC5;
#  if defined(__SAMD51__)
    // SAMD51 Code initially provided by Lutz
    /**
     * Adafruit M4 code (cores/arduino/startup.c) configures these clock generators:
     * GCLK0 = F_CPU
     * GCLK2 = 100 MHz
     * GCLK1 = 48 MHz // This Clock is present in SAMD21 and SAMD51
     * GCLK4 = 12 MHz
     * GCLK3 = XOSC32K
     */
    // Enable the TC5 clock, use generic clock generator 0 (F_CPU) for TC5
    GCLK->PCHCTRL[TC5_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK0_Val | (1 << GCLK_PCHCTRL_CHEN_Pos);
    while (GCLK->SYNCBUSY.reg > 0); // Sync GCLK for TC5

    // The TC should be disabled before the TC is reset in order to avoid undefined behavior.
    TC->CTRLA.reg &= ~TC_CTRLA_ENABLE; // Disable the Timer
    while (TC->SYNCBUSY.bit.ENABLE); // Wait for disabled
    // Reset TCx
    TC->CTRLA.reg = TC_CTRLA_SWRST;
    // When writing a '1' to the CTRLA.SWRST bit it will immediately read as '1'.
    while (TC->SYNCBUSY.bit.SWRST); // CTRL.SWRST will be cleared by hardware when the peripheral has been reset.

    // SAMD51 has F_CPU = 120 MHz
    TC->CC[0].reg = ((F_CPU / (256 * SERVO_REFRESH_FREQUENCY)) - 1);  //  (9375 - 1) at 120 MHz and 256 prescaler. With prescaler 64 we get 37500-1.
    /*
     * Set timer counter mode to 16 bits, set mode as match frequency, prescaler is DIV256, start counter
     */
    TC->WAVE.reg = TC_WAVE_WAVEGEN_MFRQ;
    TC->CTRLA.reg |= TC_CTRLA_MODE_COUNT16 | TC_CTRLA_PRESCALER_DIV256 | TC_CTRLA_ENABLE;
//    while (TC->STATUS.bit.SYNCBUSY == 1);                                // The next commands do an implicit wait :-)

#  else
    // Enable GCLK and select GCLK0 (F_CPU) as clock for TC4 and TC5
    GCLK->CLKCTRL.reg = (uint16_t) (GCLK_CLKCTRL_CLKEN | GCLK_CLKCTRL_GEN_GCLK0 | GCLK_CLKCTRL_ID(GCM_TC4_TC5)); // GCLK0 is F_CPU | 48 MHz
//    while (GCLK->STATUS.bit.SYNCBUSY) // not required to wait
//        ;

    // The TC should be disabled before the TC is reset in order to avoid undefined behavior.
    TC->CTRLA.reg &= ~TC_CTRLA_ENABLE;
    // 14.3.2.2 When write-synchronization is ongoing for a register, any subsequent write attempts to this register will be discarded, and an error will be reported.
    // 14.3.1.4 It is also possible to perform the next read/write operation and wait,
    // as this next operation will be started once the previous write/read operation is synchronized and/or complete. ???
    while (TC->STATUS.bit.SYNCBUSY == 1); // wait for sync to ensure that we can write again to COUNT16.CTRLA.reg
    // Reset TCx
    TC->CTRLA.reg = TC_CTRLA_SWRST;
    // When writing a '1' to the CTRLA.SWRST bit it will immediately read as '1'.
    while (TC->CTRLA.bit.SWRST); // CTRL.SWRST will be cleared by hardware when the peripheral has been reset.

    TC->CC[0].reg = ((F_CPU  / (64 * SERVO_REFRESH_FREQUENCY)) - 1);    // (15000 - 1) at 48 Mhz and 64 prescaler.
    /*
     * Set timer counter mode to 16 bits, set mode as match frequency, prescaler is DIV64 => 750 kHz clock, start counter
     */
    TC->CTRLA.reg |= TC_CTRLA_MODE_COUNT16| TC_CTRLA_WAVEGEN_MFRQ | TC_CTRLA_PRESCALER_DIV64 | TC_CTRLA_ENABLE;
//    while (TC->STATUS.bit.SYNCBUSY == 1);                                // The next commands do an implicit wait :-)

#  endif // defined(__SAMD51__)
    // Common SAMD here
    // Configure interrupt request
    NVIC_DisableIRQ(TC5_IRQn);
    NVIC_ClearPendingIRQ(TC5_IRQn);
    NVIC_SetPriority(TC5_IRQn, 0);
    NVIC_EnableIRQ(TC5_IRQn);

    // Enable the TC5 interrupt request
    TC->INTENSET.bit.MC0 = 1;
//    while (TC->STATUS.reg & TC_STATUS_SYNCBUSY) // Not required to wait at end of function
//        ; // wait until TC5 is done syncing

//#elif defined(ARDUINO_ARCH_APOLLO3)
//    // use timer 3 segment A
//    am_hal_ctimer_clear(3, AM_HAL_CTIMER_TIMERA); // reset timer
//    // only AM_HAL_CTIMER_FN_REPEAT resets counter after match (CTC mode)
//    am_hal_ctimer_config_single(3, AM_HAL_CTIMER_TIMERA,
//            (AM_HAL_CTIMER_INT_ENABLE | AM_HAL_CTIMER_HFRC_12KHZ | AM_HAL_CTIMER_FN_REPEAT));
//    am_hal_ctimer_compare_set(3, AM_HAL_CTIMER_TIMERA, 0, 12000 / SERVO_REFRESH_FREQUENCY);
//    am_hal_ctimer_start(3, AM_HAL_CTIMER_TIMERA);
//
//    am_hal_ctimer_int_register(AM_HAL_CTIMER_INT_TIMERA3, handleServoTimerInterrupt);
//    am_hal_ctimer_int_enable(AM_HAL_CTIMER_INT_TIMERA3);
//    NVIC_EnableIRQ(CTIMER_IRQn);

#elif defined(ARDUINO_ARCH_MBED)
    Timer20ms.attach(handleServoTimerInterrupt, std::chrono::microseconds(SERVO_REFRESH_INTERVAL_MICROS));

#elif defined(ARDUINO_ARCH_RP2040)
    if (ServoEasing::sInterruptsAreActive) {
        cancel_repeating_timer(&Timer20ms);
    }
    add_repeating_timer_us(SERVO_REFRESH_INTERVAL_MICROS, handleServoTimerInterruptHelper, nullptr, &Timer20ms);

#elif defined(TEENSYDUINO)
    // common for all Teensy
    Timer20ms.begin(handleServoTimerInterrupt, SERVO_REFRESH_INTERVAL_MICROS);

#else
#warning Board / CPU is not covered by definitions using pre-processor symbols -> no timer available. Please extend ServoEasing.hpp.
#endif
    ServoEasing::sInterruptsAreActive = true;
}

void disableServoEasingInterrupt() {
#if defined(LOCAL_TRACE)
    Serial.println(F("disableServoEasingInterrupt"));
#endif
#if defined(__AVR__)
#  if defined(__AVR_ATmega1280__) || defined(__AVR_ATmega2560__)
    TIMSK5 &= ~(_BV(OCIE5C)); // disable the output compare C interrupt

#  elif defined(__AVR_ATmega4808__) || defined(__AVR_ATmega4809__) || defined(__AVR_ATtiny3217__) // Thinary Nano Every with MegaCoreX, Uno WiFi Rev 2, Nano Every, Tiny Core 32 Dev Board
    TCA0.SINGLE.INTCTRL &= ~(TCA_SINGLE_OVF_bm); // disable the overflow interrupt

#  elif defined(TIMSK1)
    TIMSK1 &= ~(_BV(OCIE1B)); // disable the output compare B interrupt

#  else
#error "This AVR CPU is not supported by ServoEasing"
#  endif

#elif defined(ESP8266) || defined(ESP32)
    Timer20ms.detach();

#elif defined(STM32F1xx)   // for "Generic STM32F1 series" from STM32 Boards from STM32 cores of Arduino Board manager
    // https://github.com/stm32duino/BoardManagerFiles/raw/master/STM32/package_stm_index.json
    Timer20ms.setMode(LL_TIM_CHANNEL_CH1, TIMER_DISABLED);
    Timer20ms.detachInterrupt();

#elif defined(__STM32F1__) // for "Generic STM32F103C series" from STM32F1 Boards (STM32duino.com) of Arduino Board manager
    // http://dan.drown.org/stm32duino/package_STM32duino_index.json
    Timer20ms.setMode(TIMER_CH1, TIMER_DISABLED);
    Timer20ms.detachInterrupt(TIMER_CH1);

#elif defined(__SAM3X8E__)  // Arduino DUE
    NVIC_DisableIRQ(IRQn_FOR_20_MS_TIMER);

#elif defined(ARDUINO_ARCH_SAMD)
    TC5->COUNT16.CTRLA.reg &= ~TC_CTRLA_ENABLE;
#  if defined(__SAMD51__)
    while (TC5->COUNT16.SYNCBUSY.bit.ENABLE); //wait until TC5 is done syncing
#  else
    while (TC5->COUNT16.STATUS.reg & TC_STATUS_SYNCBUSY); //wait until TC5 is done syncing
#  endif

#elif defined(ARDUINO_ARCH_MBED) // Arduino Nano 33 BLE + Sparkfun Apollo3
    Timer20ms.detach();

#elif defined(ARDUINO_ARCH_RP2040)
    cancel_repeating_timer(&Timer20ms);

//#elif defined(ARDUINO_ARCH_APOLLO3)
//    am_hal_ctimer_int_disable(AM_HAL_CTIMER_INT_TIMERA3);

#elif defined(TEENSYDUINO)
    Timer20ms.end();
#endif
    ServoEasing::sInterruptsAreActive = false;
}

// @formatter:on
/**
 * 60 us for single servo + 160 us per servo if using I2C e.g.for PCA9685 expander at 400 kHz or + 100 at 800 kHz
 * 20 us for last interrupt
 * The first servo pulse starts just after this interrupt routine has finished
 */
#if defined(__AVR__)
#  if defined(__AVR_ATmega1280__) || defined(__AVR_ATmega2560__)
ISR(TIMER5_COMPC_vect) {
    handleServoTimerInterrupt();
}

#  elif defined(__AVR_ATmega4808__) || defined(__AVR_ATmega4809__) || defined(__AVR_ATtiny3217__) // Thinary Nano Every with MegaCoreX, Uno WiFi Rev 2, Nano Every, Tiny Core 32 Dev Board
ISR(TCA0_OVF_vect) {
    TCA0.SINGLE.INTFLAGS = TCA_SINGLE_OVF_bm; // Reset interrupt flags.
    handleServoTimerInterrupt();
}

#  else // defined(__AVR_ATmega1280__) || defined(__AVR_ATmega2560__)
ISR(TIMER1_COMPB_vect) {
#    if defined(MEASURE_SERVO_EASING_INTERRUPT_TIMING)
    digitalWriteFast(TIMING_OUTPUT_PIN, HIGH);
#    endif
    handleServoTimerInterrupt();
#    if defined(MEASURE_SERVO_EASING_INTERRUPT_TIMING)
    digitalWriteFast(TIMING_OUTPUT_PIN, LOW);
#    endif
}
#  endif

#elif defined(__SAM3X8E__)  // Arduino DUE
void HANDLER_FOR_20_MS_TIMER(void) {
#  if defined(MEASURE_SERVO_EASING_INTERRUPT_TIMING)
    digitalWrite(TIMING_OUTPUT_PIN, HIGH);
#  endif
    // Clear interrupt
    TC_GetStatus(TC_FOR_20_MS_TIMER, CHANNEL_FOR_20_MS_TIMER);//Clear channel status to fire again the interrupt.
    handleServoTimerInterrupt();
#  if defined(MEASURE_SERVO_EASING_INTERRUPT_TIMING)
    digitalWrite(TIMING_OUTPUT_PIN, LOW);
#  endif
}

#elif defined(ARDUINO_ARCH_SAMD)
void TC5_Handler(void) {
#  if defined(MEASURE_SERVO_EASING_INTERRUPT_TIMING)
    digitalWrite(TIMING_OUTPUT_PIN, HIGH);
#  endif
    // Clear interrupt
    TC5->COUNT16.INTFLAG.bit.MC0 = 1;
    handleServoTimerInterrupt();
#  if defined(MEASURE_SERVO_EASING_INTERRUPT_TIMING)
    digitalWrite(TIMING_OUTPUT_PIN, LOW);
#  endif
}

//#elif defined(ARDUINO_ARCH_APOLLO3)
//extern "C" void am_ctimer_isr(void) {
//    // Check and clear any active CTIMER interrupts.
//    uint32_t ui32Status = am_hal_ctimer_int_status_get(true);
//    am_hal_ctimer_int_clear(ui32Status);
//
//    // Run handlers for the various possible timer events.
//    am_hal_ctimer_int_service(ui32Status);
//}
#endif // defined(__AVR__)

/************************************
 * ServoEasing list functions
 ***********************************/

#if !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)
void setEasingTypeForAllServos(uint_fast8_t aEasingType) {
    setEasingTypeForMultipleServos(ServoEasing::sServoArrayMaxIndex + 1, aEasingType);
}

/**
 * Sets easing type aEasingType for the first aNumberOfServos in ServoEasingArray[]
 */
void setEasingTypeForMultipleServos(uint_fast8_t aNumberOfServos, uint_fast8_t aEasingType) {
    if (aNumberOfServos > MAX_EASING_SERVOS) {
        aNumberOfServos = MAX_EASING_SERVOS; // avoid writing behind end of ServoEasingArray
    }
    for (uint_fast8_t tServoIndex = 0; tServoIndex < aNumberOfServos; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr) {
            ServoEasing::ServoEasingArray[tServoIndex]->mEasingType = aEasingType;
        }
    }
}
#endif

void setEaseToForAllServosSynchronizeAndStartInterrupt() {
    setEaseToForAllServos();
    synchronizeAllServosAndStartInterrupt();
}

void setEaseToForAllServosSynchronizeAndStartInterrupt(uint_fast16_t aDegreesPerSecond) {
    setEaseToForAllServos(aDegreesPerSecond);
    synchronizeAllServosAndStartInterrupt();
}

/**
 * Synchronize and blocking wait until all servos are stopped
 * Take the longer duration in order to move all servos synchronously
 */
void setEaseToForAllServosSynchronizeAndWaitForAllServosToStop() {
    setEaseToForAllServos();
    synchronizeAllServosStartAndWaitForAllServosToStop();
}

void setEaseToForAllServosSynchronizeAndWaitForAllServosToStop(uint_fast16_t aDegreesPerSecond) {
    setEaseToForAllServos(aDegreesPerSecond);
    synchronizeAllServosStartAndWaitForAllServosToStop();
}

// Deprecated, just forward to new functions
void synchronizeAndEaseToArrayPositions() {
    setEaseToForAllServosSynchronizeAndWaitForAllServosToStop();
}

void synchronizeAndEaseToArrayPositions(uint_fast16_t aDegreesPerSecond) {
    setEaseToForAllServosSynchronizeAndWaitForAllServosToStop(aDegreesPerSecond);
}

/**
 * Prints content of ServoNextPositionArray for debugging purposes.
 * @param aSerial The Print object on which to write, for Arduino you can use &Serial.
 */
void printArrayPositions(Print *aSerial) {
//    uint_fast8_t tServoIndex = 0;
    aSerial->print(F("ServoNextPositionArray="));
// AJ 22.05.2019 This does not work with GCC 7.3.0 atmel6.3.1 and -Os
//    ToDo check if it still holds for the current arduino compiler
// It drops the tServoIndex < MAX_EASING_SERVOS condition, since  MAX_EASING_SERVOS is equal to the size of sServoArray
// This has only an effect if the whole sServoArray is filled up, i.e we have declared MAX_EASING_SERVOS ServoEasing objects.
//    while (ServoEasing::ServoEasingArray[tServoIndex] != nullptr && tServoIndex < MAX_EASING_SERVOS) {
//        aSerial->print(ServoEasingNextPositionArray[tServoIndex]);
//        aSerial->print(F(" | "));
//        tServoIndex++;
//    }

// switching conditions cures the bug
//    while (tServoIndex < MAX_EASING_SERVOS && ServoEasing::ServoEasingArray[tServoIndex] != nullptr) {

// this also does not work
//    for (uint_fast8_t tServoIndex = 0; ServoEasing::ServoEasingArray[tServoIndex] != nullptr && tServoIndex < MAX_EASING_SERVOS  ; ++tServoIndex) {
//        aSerial->print(ServoEasingNextPositionArray[tServoIndex]);
//        aSerial->print(F(" | "));
//    }
    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        aSerial->print(ServoEasing::ServoEasingNextPositionArray[tServoIndex]);
        aSerial->print(F(" | "));
    }
    aSerial->println();
}

void writeAllServos(int aDegreeOrMicrosecond) {
    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr) {
            ServoEasing::ServoEasingArray[tServoIndex]->write(aDegreeOrMicrosecond);
        }
    }
}

void setSpeedForAllServos(uint_fast16_t aDegreesPerSecond) {
    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr) {
            ServoEasing::ServoEasingArray[tServoIndex]->mSpeed = aDegreesPerSecond;
        }
    }
}

#if defined(va_arg)
/**
 * Sets the ServoEasingNextPositionArray[] of the first aNumberOfServos to the specified integer values
 */
void setIntegerDegreeForAllServos(uint_fast8_t aNumberOfServos, va_list *aDegreeValues) {
    if (aNumberOfServos > MAX_EASING_SERVOS) {
        aNumberOfServos = MAX_EASING_SERVOS; // avoid writing behind end of ServoEasingNextPositionArray
    }
    for (uint_fast8_t tServoIndex = 0; tServoIndex < aNumberOfServos; ++tServoIndex) {
        ServoEasing::ServoEasingNextPositionArray[tServoIndex] = va_arg(*aDegreeValues, int);
    }
}
/**
 * Sets the ServoEasingNextPositionArray[] of the first aNumberOfServos to the specified float values
 */
void setFloatDegreeForAllServos(uint_fast8_t aNumberOfServos, va_list *aDegreeValues) {
    if (aNumberOfServos > MAX_EASING_SERVOS) {
        aNumberOfServos = MAX_EASING_SERVOS; // avoid writing behind end of ServoEasingNextPositionArray
    }
    for (uint_fast8_t tServoIndex = 0; tServoIndex < aNumberOfServos; ++tServoIndex) {
        ServoEasing::ServoEasingNextPositionArray[tServoIndex] = va_arg(*aDegreeValues, double);
    }
}
#endif

#if defined(va_start)
/**
 * Sets the ServoEasingNextPositionArray[] of the first aNumberOfServos to the specified integer values
 */
void setDegreeForAllServos(uint_fast8_t aNumberOfServos, ...) {
    va_list aDegreeValues;
    va_start(aDegreeValues, aNumberOfServos);
    setIntegerDegreeForAllServos(aNumberOfServos, &aDegreeValues);
    va_end(aDegreeValues);
}

void setIntegerDegreeForAllServos(uint_fast8_t aNumberOfServos, ...) {
    va_list aDegreeValues;
    va_start(aDegreeValues, aNumberOfServos);
    setIntegerDegreeForAllServos(aNumberOfServos, &aDegreeValues);
    va_end(aDegreeValues);
}
/**
 * Sets the ServoEasingNextPositionArray[] of the first aNumberOfServos to the specified float values
 */
void setFloatDegreeForAllServos(uint_fast8_t aNumberOfServos, ...) {
    va_list aDegreeValues;
    va_start(aDegreeValues, aNumberOfServos);
    setFloatDegreeForAllServos(aNumberOfServos, &aDegreeValues);
    va_end(aDegreeValues);
}
#endif

/**
 * Sets target position using content of ServoEasingNextPositionArray.
 * Does not start interrupt/movement!
 * @return false if one servo was still moving
 */
bool setEaseToForAllServos() {
    bool tOneServoIsNotMoving = true;
    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr) {
            tOneServoIsNotMoving = ServoEasing::ServoEasingArray[tServoIndex]->setEaseTo(
                    ServoEasing::ServoEasingNextPositionArray[tServoIndex], ServoEasing::ServoEasingArray[tServoIndex]->mSpeed)
                    && tOneServoIsNotMoving;
        }
    }
    return tOneServoIsNotMoving;
}

/**
 * Sets target position using content of ServoEasingNextPositionArray and use aDegreesPerSecond instead of the one stored in mSpeed.
 * Does not start interrupt/movement!
 * @return false if one servo was still moving
 */
bool setEaseToForAllServos(uint_fast16_t aDegreesPerSecond) {
    bool tOneServoIsNotMoving = true;
    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr) {
            tOneServoIsNotMoving = ServoEasing::ServoEasingArray[tServoIndex]->setEaseTo(
                    ServoEasing::ServoEasingNextPositionArray[tServoIndex], aDegreesPerSecond) && tOneServoIsNotMoving;
        }
    }
    return tOneServoIsNotMoving;
}

/**
 * Sets target position using content of ServoEasingNextPositionArray and use aMillisForMove instead of the speed stored in mSpeed.
 * Does not start interrupt/movement!
 * @return false if one servo was still moving
 */
bool setEaseToDForAllServos(uint32_t aMillisForMove) {
    bool tOneServoIsNotMoving = true;
    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr) {
            tOneServoIsNotMoving = ServoEasing::ServoEasingArray[tServoIndex]->setEaseToD(
                    ServoEasing::ServoEasingNextPositionArray[tServoIndex], aMillisForMove) && tOneServoIsNotMoving;
        }
    }
    return tOneServoIsNotMoving;
}

bool isOneServoMoving() {
    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr && ServoEasing::ServoEasingArray[tServoIndex]->mServoMoves) {
            return true;
        }
    }
    return false;
}

void stopAllServos() {
    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr) {
            ServoEasing::ServoEasingArray[tServoIndex]->mServoMoves = false;
        }
    }
#if !defined(ENABLE_EXTERNAL_SERVO_TIMER_HANDLER)
    disableServoEasingInterrupt(); // For external handler, this must also be able to be managed externally
#endif
}

void pauseAllServos() {
#if !defined(DISABLE_PAUSE_RESUME)
    unsigned long tMillis = millis();
    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr && !ServoEasing::ServoEasingArray[tServoIndex]->mServoIsPaused) {
            ServoEasing::ServoEasingArray[tServoIndex]->mServoIsPaused = true;
            ServoEasing::ServoEasingArray[tServoIndex]->mMillisAtStopMove = tMillis;
        }
    }
#endif
}

void resumeWithInterruptsAllServos() {
    resumeWithoutInterruptsAllServos();
    enableServoEasingInterrupt(); // do it once
}

void resumeWithoutInterruptsAllServos() {
    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr) {
            ServoEasing::ServoEasingArray[tServoIndex]->resumeWithoutInterrupts();
        }
    }
}

/**
 * @return true if all Servos reached endAngle / stopped
 */
bool updateAllServos() {
#if defined(LOCAL_TRACE)
//    Serial.print(F("ua "));
#endif

    bool tAllServosStopped = true;
    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr) {
            tAllServosStopped = ServoEasing::ServoEasingArray[tServoIndex]->update() && tAllServosStopped;
        }
    }
#if defined(PRINT_FOR_SERIAL_PLOTTER)
    Serial.println(); // End of one complete data set
#endif
    return tAllServosStopped;
}

/**
 * Blocking wait until all servos are stopped
 */
void updateAndWaitForAllServosToStop() {
    do {
        // First do the delay, then check for update, since we are probably called directly after start and there is nothing to move yet
        delay(SERVO_REFRESH_INTERVAL_MILLIS); // 20 ms
    } while (!updateAllServos());
}

/**
 * @param aMillisDelay the milliseconds for blocking wait and update
 * @param aTerminateDelayIfAllServosStopped if true, function returns before aMillisDelay if all servos are stopped
 * @return true if all Servos reached endAngle / stopped
 */
bool delayAndUpdateAndWaitForAllServosToStop(unsigned long aMillisDelay, bool aTerminateDelayIfAllServosStopped) {
    while (true) {
        // First do the delay, then check for update, since we are probably called directly after start and there is nothing to move yet
        if (aMillisDelay > SERVO_REFRESH_INTERVAL_MILLIS) {
            aMillisDelay -= SERVO_REFRESH_INTERVAL_MILLIS;
            delay(SERVO_REFRESH_INTERVAL_MILLIS); // 20 ms
            if (updateAllServos() && aTerminateDelayIfAllServosStopped) {
                // terminate delay here and return
                return true;
            }
        } else {
            delay(aMillisDelay);
            return updateAllServos();
        }
    }
}

/**
 * Synchronize and blocking wait until all servos are stopped
 */
void synchronizeAllServosStartAndWaitForAllServosToStop() {
    synchronizeAllServosAndStartInterrupt(false);
    updateAndWaitForAllServosToStop();
}

/**
 * Take the longest duration in order to move all servos synchronously
 * @param aSynchronizeToMinimumDuration - Take the shortest duration for synchronizing
 */
void synchronizeAllServosAndStartInterrupt(bool aStartUpdateByInterrupt, bool aSynchronizeToMinimumDuration) {
    /*
     * Find maximum duration and one start time
     */
    uint32_t tMillisForCompleteMove = 0;
    if (aSynchronizeToMinimumDuration) {
        tMillisForCompleteMove = __UINT32_MAX__;
    }
    uint32_t tMillisAtStartMove = 0;

    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr && ServoEasing::ServoEasingArray[tServoIndex]->mServoMoves) {
            // Here we process only servos which really moves
            if (aSynchronizeToMinimumDuration) {
                if (tMillisForCompleteMove > ServoEasing::ServoEasingArray[tServoIndex]->mMillisForCompleteMove) {
                    tMillisForCompleteMove = ServoEasing::ServoEasingArray[tServoIndex]->mMillisForCompleteMove;
                }
            } else {
                if (tMillisForCompleteMove < ServoEasing::ServoEasingArray[tServoIndex]->mMillisForCompleteMove) {
                    tMillisForCompleteMove = ServoEasing::ServoEasingArray[tServoIndex]->mMillisForCompleteMove;
                }
            }
            // Any value is OK, but it must be of an active servo
            tMillisAtStartMove = ServoEasing::ServoEasingArray[tServoIndex]->mMillisAtStartMove;
        }
    }

#if defined(LOCAL_TRACE)
    Serial.print(ServoEasing::sServoArrayMaxIndex + 1);
    Serial.print(F(" servos, MillisAtStartMove="));
    Serial.print(tMillisAtStartMove);
    Serial.print(F(", MillisForCompleteMove="));
    Serial.println(tMillisForCompleteMove);
    Serial.flush();
#endif

    /*
     * Set maximum duration and start time to all servos
     * Synchronize start time to avoid race conditions at the end of movement
     * We assume, that the ISR is not running here, so mMillisAtStartMove is not read while writing :-)
     */
    for (uint_fast8_t tServoIndex = 0; tServoIndex <= ServoEasing::sServoArrayMaxIndex; ++tServoIndex) {
        if (ServoEasing::ServoEasingArray[tServoIndex] != nullptr && ServoEasing::ServoEasingArray[tServoIndex]->mServoMoves) {
            ServoEasing::ServoEasingArray[tServoIndex]->mMillisAtStartMove = tMillisAtStartMove; // let them all start at the same time
            ServoEasing::ServoEasingArray[tServoIndex]->mMillisForCompleteMove = tMillisForCompleteMove;
        }
    }

    if (aStartUpdateByInterrupt) {
        enableServoEasingInterrupt();
    }
}

#if !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)
/*********************************************************
 * Included easing functions
 * Input is from 0.0 to 1.0 with 0.0 -> 0 % and 1.0 -> 100% completion of time between the two endpoints
 * Output is from 0.0 to 1.0 with: 0.0 -> 0 % and 1.0 -> 100% completion of movement (e.g. 1.1 is 10% overshot)
 ********************************************************/
/**
 * The simplest non linear easing function
 */
float ServoEasing::QuadraticEaseIn(float aFactorOfTimeCompletion) {
    return (aFactorOfTimeCompletion * aFactorOfTimeCompletion);
}

float ServoEasing::CubicEaseIn(float aFactorOfTimeCompletion) {
    return (aFactorOfTimeCompletion * QuadraticEaseIn(aFactorOfTimeCompletion));
}

float ServoEasing::QuarticEaseIn(float aFactorOfTimeCompletion) {
    return QuadraticEaseIn(QuadraticEaseIn(aFactorOfTimeCompletion));
}

/**
 * Take half of negative cosines of first quadrant
 * Is behaves almost like QUADRATIC
 */
float ServoEasing::SineEaseIn(float aFactorOfTimeCompletion) {
    return sin((aFactorOfTimeCompletion - 1) * M_PI_2) + 1;
}

/**
 * It is very fast in the middle!
 * see: https://easings.net/#easeInOutCirc
 * and https://github.com/warrenm/AHEasing/blob/master/AHEasing/easing.c
 */
float ServoEasing::CircularEaseIn(float aFactorOfTimeCompletion) {
    return 1 - sqrt(1 - (aFactorOfTimeCompletion * aFactorOfTimeCompletion));
}

/**
 * see: https://easings.net/#easeInOutBack
 * and https://github.com/warrenm/AHEasing/blob/master/AHEasing/easing.c
 */
float ServoEasing::BackEaseIn(float aFactorOfTimeCompletion) {
    return (aFactorOfTimeCompletion * aFactorOfTimeCompletion * aFactorOfTimeCompletion)
            - (aFactorOfTimeCompletion * sin(aFactorOfTimeCompletion * M_PI));
}

/**
 * see: https://easings.net/#easeInOutElastic
 * and https://github.com/warrenm/AHEasing/blob/master/AHEasing/easing.c
 */
float ServoEasing::ElasticEaseIn(float aFactorOfTimeCompletion) {
    return sin(13 * M_PI_2 * aFactorOfTimeCompletion) * pow(2, 10 * (aFactorOfTimeCompletion - 1));
}

#define PART_OF_LINEAR_MOVEMENT         0.8
#define PART_OF_BOUNCE_MOVEMENT         (1.0 - PART_OF_LINEAR_MOVEMENT)
#define PART_OF_BOUNCE_MOVEMENT_HALF    ((1.0 - PART_OF_LINEAR_MOVEMENT) / 2) // 0.1

#define OVERSHOOT_AMOUNT_MICROS         50 // around 5 degree

/**
 * PRECISION (LinearWithQuadraticBounce) is like linear, but adds a 5 degree bounce in the last 20 % of the movement time at one direction.
 * So the target position is always approached from one side. This enables it to taken out the slack/backlash of any hardware moved by the servo.
 * IN = Negative bounce for movings from above (go in to origin)
 * OUT = Positive bounce for movings from below (go out from origin) we are called with 1.0 to 0.0
 * @return For non bounce phase of movement, return float value. For bouncing phase, return microseconds.
 */
float ServoEasing::LinearWithQuadraticBounce(float aFactorOfTimeCompletion) {
    if (((mEasingType & CALL_STYLE_OUT) && mDeltaMicroseconds < 0)
            || ((mEasingType & CALL_STYLE_OUT) == 0 && mDeltaMicroseconds >= 0)) {
        // Use linear moving for this direction/type combination.
        return aFactorOfTimeCompletion;
    } else {
        if (mEasingType & CALL_STYLE_OUT) {
            aFactorOfTimeCompletion = 1 - aFactorOfTimeCompletion; // reverse the reverse calling :-) so we have from 0.0 to 1.0
        }

        /*
         * We are approaching from the direction, which requires a bounce.
         * Use scaled linear moving the first 80 % of the movement, and add a quadratic bounce for the remaining 20%.
         */
        if (aFactorOfTimeCompletion < PART_OF_LINEAR_MOVEMENT) {
// The linear part, return scaled up float aFactorOfTimeCompletion
            aFactorOfTimeCompletion = aFactorOfTimeCompletion * (1.0 / PART_OF_LINEAR_MOVEMENT);
            if (mEasingType & CALL_STYLE_OUT) {
                return 1 - aFactorOfTimeCompletion; // must return reverse factor
            }
            return aFactorOfTimeCompletion; // for IN function, return plain factor

        } else {
            /*
             * The bounce for the IN function (aFactorOfTimeCompletion from 0.8 to 1.0)
             */
            float tRemainingFactor;
            if (aFactorOfTimeCompletion < (1.0 - PART_OF_BOUNCE_MOVEMENT_HALF)) {
                // Between 80 % and 90 % here. Starting part of the overshoot bounce
                tRemainingFactor = aFactorOfTimeCompletion - PART_OF_LINEAR_MOVEMENT; // tRemainingFactor - 0.8 -> 0.0 to 0.1
                tRemainingFactor = tRemainingFactor * (1 / PART_OF_BOUNCE_MOVEMENT_HALF); // tRemainingFactor is 0.0 to 1.0
                tRemainingFactor = 1.0 - tRemainingFactor; // tRemainingFactor is 1.0 to 0.0 -> quadratic out
            } else {
                // Between 90 % and 100 % here. Returning part of the overshoot bounce
                tRemainingFactor = aFactorOfTimeCompletion - (1.0 - PART_OF_BOUNCE_MOVEMENT_HALF); // tRemainingFactor - 0.9 -> 0.0 to 0.1
                tRemainingFactor = tRemainingFactor * (1 / PART_OF_BOUNCE_MOVEMENT_HALF); // tRemainingFactor is 0.0 to 1.0 -> quadratic in
            }

            uint_fast8_t tBumpMicroseconds = OVERSHOOT_AMOUNT_MICROS;

// return direct microseconds values for constant bump
            if (mEasingType & CALL_STYLE_OUT) {
                /*
                 * Positive bounce for movings from below
                 * must compensate for processing at update by: tFactorOfMovementCompletion = 1.0 - (callEasingFunction(1.0 - tFactorOfTimeCompletion));
                 */
                return -(mEndMicroseconds + tBumpMicroseconds - 1 - (tBumpMicroseconds * tRemainingFactor * tRemainingFactor));
            } else {
                /*
                 * Negative bounce for movings from above
                 */
                return mEndMicroseconds + (tBumpMicroseconds * tRemainingFactor * tRemainingFactor) - tBumpMicroseconds;
            }
        }
    }
}

/**
 * !!! ATTENTION !!! we have only the out function implemented
 * see: https://easings.net/de#easeOutBounce
 * and https://github.com/warrenm/AHEasing/blob/master/AHEasing/easing.c
 */
float ServoEasing::EaseOutBounce(float aFactorOfTimeCompletion) {
    float tFactorOfMovementCompletion;
    if (aFactorOfTimeCompletion < 4 / 11.0) {
        tFactorOfMovementCompletion = (121 * aFactorOfTimeCompletion * aFactorOfTimeCompletion) / 16.0;
    } else if (aFactorOfTimeCompletion < 8 / 11.0) {
        tFactorOfMovementCompletion = (363 / 40.0 * aFactorOfTimeCompletion * aFactorOfTimeCompletion)
                - (99 / 10.0 * aFactorOfTimeCompletion) + 17 / 5.0;
    } else if (aFactorOfTimeCompletion < 9 / 10.0) {
        tFactorOfMovementCompletion = (4356 / 361.0 * aFactorOfTimeCompletion * aFactorOfTimeCompletion)
                - (35442 / 1805.0 * aFactorOfTimeCompletion) + 16061 / 1805.0;
    } else {
        tFactorOfMovementCompletion = (54 / 5.0 * aFactorOfTimeCompletion * aFactorOfTimeCompletion)
                - (513 / 25.0 * aFactorOfTimeCompletion) + 268 / 25.0;
    }
    return tFactorOfMovementCompletion;
}
#endif // !defined(PROVIDE_ONLY_LINEAR_MOVEMENT)

/************************************
 * Convenience I2C check function
 * One version as class methods and one version as static function
 ***********************************/
#if defined(USE_PCA9685_SERVO_EXPANDER)
/**
 * Check if I2C communication is possible. If not, we will wait forever at endTransmission.
 * 0x40 is default PCA9685 address
 * @param aSerial The Print object on which to write, for Arduino you can use &Serial.
 * @return true if error happened, i.e. device is not attached at this address.
 */
#if defined(__AVR__)
bool ServoEasing::InitializeAndCheckI2CConnection(Print *aSerial) // Print instead of Stream saves 95 bytes flash
#else
bool ServoEasing::InitializeAndCheckI2CConnection(Stream *aSerial) // Print has no flush()
#endif
{
    return initializeAndCheckI2CConnection(aSerial);
}
#if defined(__AVR__)
bool ServoEasing::initializeAndCheckI2CConnection(Print *aSerial) // Print instead of Stream saves 95 bytes flash
#else
bool ServoEasing::initializeAndCheckI2CConnection(Stream *aSerial) // Print has no flush()
#endif
        {
#if !defined(USE_SOFT_I2C_MASTER)
    // Initialize wire before checkI2CConnection()
    I2CInit();
    return checkI2CConnection(mPCA9685I2CAddress, aSerial, mI2CClass);
#else
    return checkI2CConnection(mPCA9685I2CAddress, aSerial);
#endif
}

#if defined(USE_SOFT_I2C_MASTER)
#  if defined(__AVR__)
bool checkI2CConnection(uint8_t aI2CAddress, Print *aSerial) // Print instead of Stream saves 95 bytes flash
#  else
bool checkI2CConnection(uint8_t aI2CAddress, Stream *aSerial) // Print has no flush(), so we must take Stream
#  endif
#else
#  if defined(__AVR__)
bool checkI2CConnection(uint8_t aI2CAddress, Print *aSerial, TwoWire *aI2CClass)
#  else
bool checkI2CConnection(uint8_t aI2CAddress, Stream *aSerial, TwoWire *aI2CClass)
#  endif
#endif
        {

    bool tRetValue = false;
    aSerial->print(F("Try to communicate with " STR(I2C_CLOCK_FREQUENCY) " Hz with I2C device at address=0x"));
    aSerial->println(aI2CAddress, HEX);
    aSerial->flush();

    // Initialize wire
#if defined(USE_SOFT_I2C_MASTER)
    if(i2c_init()){
        if(!i2c_start(aI2CAddress << 1)){
            aSerial->println(F("No acknowledge received from the slave"));
            aSerial->print(F("Communication with I2C was successful, but found no"));
            tRetValue = true;
        } else {
            aSerial->print(F("Found"));
        }
        i2c_stop();
        aSerial->print(F(" I2C device attached at address: 0x"));
        aSerial->println(aI2CAddress, HEX);
    } else {
        aSerial->println(F("I2C init failed"));
        tRetValue = true; // return error, otherwise caller assumes a working connection
    }
#else // defined(USE_SOFT_I2C_MASTER)

#  if defined (ARDUINO_ARCH_AVR) // Other platforms do not have this new function
    do {
        aI2CClass->beginTransmission(aI2CAddress);
        if (aI2CClass->getWireTimeoutFlag()) {
            aSerial->println(F("Timeout accessing I2C bus. Wait for bus becoming available"));
            aI2CClass->clearWireTimeoutFlag();
            delay(100);
        } else {
            break;
        }
    } while (true);
#  else
    aI2CClass->beginTransmission(aI2CAddress);
#  endif

    uint8_t tWireReturnCode = aI2CClass->endTransmission(true);
    if (tWireReturnCode == 0) {
        aSerial->print(F("Found"));
    } else {
        aSerial->print(F("Error code="));
        aSerial->print(tWireReturnCode);
        aSerial->print(F(". Communication with I2C was successful, but found no"));
        tRetValue = true;
    }
    aSerial->print(F(" I2C device attached at address: 0x"));
    aSerial->println(aI2CAddress, HEX);
#endif // defined(USE_SOFT_I2C_MASTER)

    if (tRetValue) {
        aSerial->println(F("PCA9685 expander not connected. Check power supply, try to reduce I2C clock of " STR(I2C_CLOCK_FREQUENCY) " Hz (I2C_CLOCK_FREQUENCY in ServoEasing.h) or pull-up resistor values."));
    }
    return tRetValue;
}
# endif // defined(USE_PCA9685_SERVO_EXPANDER)

#if defined(LOCAL_DEBUG)
#undef LOCAL_DEBUG
#endif
#if defined(LOCAL_TRACE)
#undef LOCAL_TRACE
#endif
#endif // _SERVO_EASING_HPP
