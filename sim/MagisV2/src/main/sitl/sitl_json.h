/*
 * MagisV2 SITL: ArduPilot JSON physics link.
 *
 * SITL sends a binary servo packet each physics step; the physics backend
 * (Gazebo MagisPlugin, tools/json_physics.py, ...) steps once and replies with a
 * JSON state object. Protocol: ArduPilot libraries/SITL/examples/JSON.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define SITL_JSON_SERVO_MAGIC   18458u    // 16-channel servo packet
#define SITL_JSON_CHANNELS      16
#define SITL_JSON_DEFAULT_PORT  9002u
#define SITL_JSON_FRAME_RATE_HZ 1000u

/* SITL -> physics, little-endian, packed. */
typedef struct __attribute__ ( ( packed ) ) {
  uint16_t magic;
  uint16_t frame_rate;
  uint32_t frame_count;
  uint16_t pwm [ SITL_JSON_CHANNELS ];
} sitlJsonServoPacket_t;

/* Physics state, ArduPilot frames: body FRD, world NED, SI units. */
typedef struct {
  double timestamp_s;
  double gyro_frd [ 3 ];         // rad/s
  double accel_frd [ 3 ];        // specific force, m/s^2 (at rest: 0, 0, -9.81)
  double position_ned [ 3 ];     // m
  double velocity_ned [ 3 ];     // m/s
  double quaternion [ 4 ];       // w, x, y, z: rotation body FRD -> world NED
  bool has_quaternion;
} sitlJsonState_t;

/* Open the UDP link to the physics backend. */
bool sitlJsonOpen ( const char *host, uint16_t port );

/*
 * One lockstep step: send the current motor outputs, wait up to timeout_ms for
 * the backend's state, advance the virtual clock by the physics dt and update
 * the simulated sensors. Returns false on timeout (call again to resend).
 */
bool sitlJsonStep ( uint32_t timeout_ms );

/* Last state received (valid after the first successful step). */
const sitlJsonState_t *sitlJsonLastState ( void );

/* Parse one JSON state object. Exposed for tests. */
bool sitlJsonParse ( const char *json, sitlJsonState_t *out );

/* Convert a physics state into firmware sensor readings (sitlSensors). */
void sitlJsonStateToSensors ( const sitlJsonState_t *s );
