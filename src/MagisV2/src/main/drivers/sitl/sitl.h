/*
 * MagisV2 SITL (software-in-the-loop) host abstraction.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The SITL build compiles the real firmware for the host. Hardware drivers that
 * talk to sensors or block on peripheral flags are replaced by the files in this
 * directory; everything above the driver layer (IMU, PID, mixer, RX, MSP, API,
 * PlutoPilot.cpp) is unchanged.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SITL_MAX_MOTORS 4

/* ---- clock --------------------------------------------------------------- */

typedef enum {
  SITL_CLOCK_REALTIME = 0,    // micros() follows the host monotonic clock
  SITL_CLOCK_LOCKSTEP,        // micros() only advances when the simulator steps it
} sitlClockMode_e;

void sitlClockSetMode ( sitlClockMode_e mode );
sitlClockMode_e sitlClockGetMode ( void );
uint64_t sitlClockMicros64 ( void );
void sitlClockSetMicros ( uint64_t us );    // lockstep only; never moves backwards
void sitlClockAdvance ( uint64_t us );      // lockstep only

/* ---- simulated sensor state (written by the sim link, read by drivers) ---- */

/*
 * Values are in firmware *sensor* axes (the frame the real chips report in,
 * before boardalignment.cpp is applied). Conversion from the simulator frame
 * happens in the simulator bridge, not here.
 */
typedef struct sitlSensorState_s {
  float gyro_dps [ 3 ];       // deg/s
  float accel_g [ 3 ];        // specific force, units of g (level, at rest: 0,0,+1)
  float mag_gauss [ 3 ];      // gauss
  float pressure_pa;          // Pa
  float temperature_c;        // deg C
  float vbat_v;               // battery voltage, V
  float current_a;            // battery current, A
} sitlSensorState_t;

extern sitlSensorState_t sitlSensors;

void sitlSensorsSetDefaults ( void );

/* ---- motors -------------------------------------------------------------- */

extern volatile uint16_t sitlMotorOutput [ SITL_MAX_MOTORS ];    // raw values passed to pwmWriteMotor

/* ---- serial -------------------------------------------------------------- */

void sitlSerialSetBasePort ( uint16_t port );
void sitlSerialPoll ( void );    // service TCP sockets; call from the main loop

/* ---- config storage ------------------------------------------------------ */

void sitlFlashSetPath ( const char *path );
void sitlFlashLoad ( void );    // load persisted config into emulated flash

/* ---- emulated peripheral memory ----------------------------------------- */

void sitlMapPeripheralMemory ( void );

#ifdef __cplusplus
}
#endif
