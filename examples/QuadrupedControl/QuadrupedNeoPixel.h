/*
 * QuadrupedNeoPixel.h
 *
 *  Copyright (C) 2019-2026  Armin Joachimsmeyer
 *
 *  This file is part of QuadrupedControl https://github.com/ArminJo/QuadrupedControl.
 *  This file is part of ServoEasing https://github.com/ArminJo/ServoEasing.
 *
 *  QuadrupedControl and ServoEasing are free software: you can redistribute it and/or modify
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

#ifndef _QUADRUPED_NEOPIXEL_H
#define _QUADRUPED_NEOPIXEL_H

#if defined(QUADRUPED_HAS_NEOPIXEL)
#include <NeoPatterns.h>

#define PIN_NEOPIXEL_TRACK    4
// How many NeoPixels are mounted?
#define NUM_PIXELS      24

#define PIXELS_ON_ONE_BAR      8
#define PIXEL_OFFSET_RIGHT_BAR 0
#define PIXEL_OFFSET_FRONT_BAR PIXELS_ON_ONE_BAR
#define PIXEL_OFFSET_LEFT_BAR (2*PIXELS_ON_ONE_BAR)

void initNeoPatterns();

void doPattern1();
void doPattern2();
void doPatternStripes();
void doPatternHeartbeat();
void doPatternFire();

void doWipeOutPatterns();

bool isAtLeastOnePatternActive();

void showPatternSynchronizedWithServos();

void handleAutomaticMovementPattern();
void handleQuadrupedNeoPixelUpdate();
void handleServoTimerInterrupt();

uint16_t getDelayFromSpeed();

extern NeoPatterns QuadrupedNeoPixelBar; // The main 24 pixel bar containing all the other 3 logical NeoPatterns objects.
extern NeoPatterns RightNeoPixelBar;     // 8 Pixel bar at the right
extern NeoPatterns FrontNeoPixelBar;
extern NeoPatterns LeftNeoPixelBar;
extern color32_t sBarBackgroundColorArrayForDistance[]; // // The color background for front distance bar

extern volatile bool sAtLeastOnePatternsIsActive; // True if at least one pattern is active => call update()
extern bool sCleanPatternAfterEnd; // Do a wipe out after pattern ended
extern bool sShowPatternSynchronizedWithServos; // Flag set e.g. by main loop to force to show the pattern (e.g.distance value) synchronized with servo interrupts.

#endif // #if defined(QUADRUPED_HAS_NEOPIXEL)

#endif // _QUADRUPED_NEOPIXEL_H
