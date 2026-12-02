/*
 * MagisV2 SITL: motor output capture.
 *
 * The real pwm_output.cpp is compiled unchanged (its timer register writes land
 * in emulated memory). The SITL link wraps pwmWriteMotor() with
 * -Wl,--wrap=pwmWriteMotor so every command the mixer sends is recorded here
 * and forwarded to the real implementation.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "platform.h"
#include "drivers/sitl/sitl.h"

volatile uint16_t sitlMotorOutput [ SITL_MAX_MOTORS ];

extern "C" {

void __real_pwmWriteMotor ( uint8_t index, uint16_t value );

void __wrap_pwmWriteMotor ( uint8_t index, uint16_t value ) {
  if ( index < SITL_MAX_MOTORS ) sitlMotorOutput [ index ] = value;
  __real_pwmWriteMotor ( index, value );
}

}    // extern "C"
