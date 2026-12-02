/*
 * MagisV2 SITL: ArduPilot JSON physics link.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <netdb.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "platform.h"
#include "common/axis.h"
#include "drivers/sitl/sitl.h"
#include "sitl/sitl_json.h"

#define GRAVITY_MSS       9.80665
#define RAD_TO_DEG        ( 180.0 / M_PI )
#define ISA_SEA_LEVEL_PA  101325.0
#define ISA_SEA_LEVEL_C   25.0

/*
 * Earth magnetic field in NED, gauss. Roughly northern India (horizontal
 * ~0.33 G, inclination ~45 deg). Only the direction matters to the firmware.
 */
static const double EARTH_FIELD_NED_GAUSS [ 3 ] = { 0.33, 0.0, 0.33 };

static int sock = -1;
static uint32_t frameCount = 0;
static uint32_t staleDropped = 0;    // late physics replies skipped (see sitlJsonStep)
static sitlJsonState_t lastState;
static bool haveState = false;

/* -------------------------------------------------------------------------- */
/* JSON parsing (only the fields we need; tolerant of extra fields)            */
/* -------------------------------------------------------------------------- */

static const char *findKey ( const char *json, const char *key ) {
  char pattern [ 64 ];
  snprintf ( pattern, sizeof ( pattern ), "\"%s\"", key );
  const char *p = strstr ( json, pattern );
  if ( ! p ) return NULL;
  p += strlen ( pattern );
  while ( *p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' ) p++;
  if ( *p != ':' ) return NULL;
  p++;
  while ( *p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' ) p++;
  return p;
}

static bool jsonNumber ( const char *json, const char *key, double *out ) {
  const char *p = findKey ( json, key );
  if ( ! p ) return false;
  char *end;
  *out = strtod ( p, &end );
  return end != p;
}

static bool jsonArray ( const char *json, const char *key, double *out, int n ) {
  const char *p = findKey ( json, key );
  if ( ! p || *p != '[' ) return false;
  p++;
  for ( int i = 0; i < n; i++ ) {
    while ( *p == ' ' || *p == ',' || *p == '\t' || *p == '\n' || *p == '\r' ) p++;
    char *end;
    out [ i ] = strtod ( p, &end );
    if ( end == p ) return false;
    p = end;
  }
  return true;
}

static void eulerToQuaternion ( double roll, double pitch, double yaw, double q [ 4 ] ) {
  double cr = cos ( roll / 2 ), sr = sin ( roll / 2 );
  double cp = cos ( pitch / 2 ), sp = sin ( pitch / 2 );
  double cy = cos ( yaw / 2 ), sy = sin ( yaw / 2 );
  q [ 0 ] = cr * cp * cy + sr * sp * sy;
  q [ 1 ] = sr * cp * cy - cr * sp * sy;
  q [ 2 ] = cr * sp * cy + sr * cp * sy;
  q [ 3 ] = cr * cp * sy - sr * sp * cy;
}

bool sitlJsonParse ( const char *json, sitlJsonState_t *out ) {
  sitlJsonState_t s;
  memset ( &s, 0, sizeof ( s ) );
  if ( ! jsonNumber ( json, "timestamp", &s.timestamp_s ) ) return false;
  if ( ! jsonArray ( json, "gyro", s.gyro_frd, 3 ) ) return false;
  if ( ! jsonArray ( json, "accel_body", s.accel_frd, 3 ) ) return false;
  if ( ! jsonArray ( json, "position", s.position_ned, 3 ) ) return false;
  jsonArray ( json, "velocity", s.velocity_ned, 3 );
  if ( jsonArray ( json, "quaternion", s.quaternion, 4 ) ) {
    s.has_quaternion = true;
  } else {
    double euler [ 3 ];
    if ( ! jsonArray ( json, "attitude", euler, 3 ) ) return false;
    eulerToQuaternion ( euler [ 0 ], euler [ 1 ], euler [ 2 ], s.quaternion );
    s.has_quaternion = true;
  }
  *out = s;
  return true;
}

/* -------------------------------------------------------------------------- */
/* Frames and sensor synthesis                                                 */
/* -------------------------------------------------------------------------- */

/*
 * Firmware board frame is FLU (x forward, y left, z up); see
 * docs/development/SITL-Plan.md. ArduPilot JSON body frame is FRD.
 */
static void frdToFlu ( const double frd [ 3 ], double flu [ 3 ] ) {
  flu [ 0 ] = frd [ 0 ];
  flu [ 1 ] = -frd [ 1 ];
  flu [ 2 ] = -frd [ 2 ];
}

/* v_body = R^T v_world, where q rotates body -> world. */
static void worldToBody ( const double q [ 4 ], const double w [ 3 ], double b [ 3 ] ) {
  double qw = q [ 0 ], qx = q [ 1 ], qy = q [ 2 ], qz = q [ 3 ];
  double n = sqrt ( qw * qw + qx * qx + qy * qy + qz * qz );
  if ( n <= 0 ) {
    b [ 0 ] = w [ 0 ], b [ 1 ] = w [ 1 ], b [ 2 ] = w [ 2 ];
    return;
  }
  qw /= n, qx /= n, qy /= n, qz /= n;
  double r [ 3 ][ 3 ] = {
    { 1 - 2 * ( qy * qy + qz * qz ), 2 * ( qx * qy - qw * qz ), 2 * ( qx * qz + qw * qy ) },
    { 2 * ( qx * qy + qw * qz ), 1 - 2 * ( qx * qx + qz * qz ), 2 * ( qy * qz - qw * qx ) },
    { 2 * ( qx * qz - qw * qy ), 2 * ( qy * qz + qw * qx ), 1 - 2 * ( qx * qx + qy * qy ) },
  };
  for ( int i = 0; i < 3; i++ ) b [ i ] = r [ 0 ][ i ] * w [ 0 ] + r [ 1 ][ i ] * w [ 1 ] + r [ 2 ][ i ] * w [ 2 ];
}

void sitlJsonStateToSensors ( const sitlJsonState_t *s ) {
  double v [ 3 ];

  /* ICM20948: board frame, no alignment (ALIGN_DEFAULT = CW0). */
  frdToFlu ( s->gyro_frd, v );
  for ( int i = 0; i < 3; i++ ) sitlSensors.gyro_dps [ i ] = ( float ) ( v [ i ] * RAD_TO_DEG );
  frdToFlu ( s->accel_frd, v );
  for ( int i = 0; i < 3; i++ ) sitlSensors.accel_g [ i ] = ( float ) ( v [ i ] / GRAVITY_MSS );

  /* ICP-10111: ISA pressure at the simulated altitude. */
  double alt = -s->position_ned [ 2 ];
  sitlSensors.pressure_pa   = ( float ) ( ISA_SEA_LEVEL_PA * pow ( 1.0 - 2.25577e-5 * alt, 5.25588 ) );
  sitlSensors.temperature_c = ( float ) ( ISA_SEA_LEVEL_C - 0.0065 * alt );

  /*
   * AK09916: field in body FLU, then the inverse of the target's
   * MAG_AK09916_ALIGN (CW180_DEG_FLIP: x, -y, -z; its own inverse), so that
   * boardalignment.cpp recovers the board-frame field.
   */
  double magFrd [ 3 ], magFlu [ 3 ];
  worldToBody ( s->quaternion, EARTH_FIELD_NED_GAUSS, magFrd );
  frdToFlu ( magFrd, magFlu );
  sitlSensors.mag_gauss [ 0 ] = ( float ) magFlu [ 0 ];
  sitlSensors.mag_gauss [ 1 ] = ( float ) -magFlu [ 1 ];
  sitlSensors.mag_gauss [ 2 ] = ( float ) -magFlu [ 2 ];
}

/* -------------------------------------------------------------------------- */
/* UDP link                                                                    */
/* -------------------------------------------------------------------------- */

bool sitlJsonOpen ( const char *host, uint16_t port ) {
  struct addrinfo hints, *res = NULL;
  memset ( &hints, 0, sizeof ( hints ) );
  hints.ai_family   = AF_INET;
  hints.ai_socktype = SOCK_DGRAM;
  char portStr [ 8 ];
  snprintf ( portStr, sizeof ( portStr ), "%u", port );
  if ( getaddrinfo ( host, portStr, &hints, &res ) != 0 || ! res ) {
    fprintf ( stderr, "[SITL] cannot resolve physics host %s\n", host );
    return false;
  }
  sock = socket ( AF_INET, SOCK_DGRAM, 0 );
  if ( sock < 0 || connect ( sock, res->ai_addr, res->ai_addrlen ) < 0 ) {
    fprintf ( stderr, "[SITL] cannot open UDP link to %s:%u: %s\n", host, port, strerror ( errno ) );
    freeaddrinfo ( res );
    return false;
  }
  freeaddrinfo ( res );
  fprintf ( stderr, "[SITL] JSON physics link -> udp://%s:%u (lockstep)\n", host, port );
  return true;
}

const sitlJsonState_t *sitlJsonLastState ( void ) {
  return haveState ? &lastState : NULL;
}

static void sendServo ( void ) {
  sitlJsonServoPacket_t pkt;
  memset ( &pkt, 0, sizeof ( pkt ) );
  pkt.magic       = SITL_JSON_SERVO_MAGIC;
  pkt.frame_rate  = SITL_JSON_FRAME_RATE_HZ;
  pkt.frame_count = frameCount;
  for ( int i = 0; i < SITL_MAX_MOTORS; i++ ) pkt.pwm [ i ] = sitlMotorOutput [ i ];
  /* ECONNREFUSED just means the backend is not up yet. */
  send ( sock, &pkt, sizeof ( pkt ), 0 );
}

bool sitlJsonStep ( uint32_t timeout_ms ) {
  if ( sock < 0 ) return false;
  sendServo ( );

  struct pollfd pfd = { sock, POLLIN, 0 };
  if ( poll ( &pfd, 1, ( int ) timeout_ms ) <= 0 ) return false;

  char buf [ 2048 ];
  ssize_t n = recv ( sock, buf, sizeof ( buf ) - 1, 0 );
  if ( n <= 0 ) return false;

  /*
   * Drain and keep the newest state. A reply that arrives after a timeout
   * (the backend stalls while Gazebo spawns models, CPU contention, ...) is
   * followed by the reply to the servo packet resent after the timeout; reading
   * only one datagram per step would leave the firmware one physics frame
   * behind per stall, for good. Stale frames make the attitude estimator and
   * the rate loops run on old sensor data (seen as random crashes of the
   * first-connected drone in multi-drone sims).
   */
  char newer [ sizeof ( buf ) ];
  for ( ;; ) {
    ssize_t m = recv ( sock, newer, sizeof ( newer ) - 1, MSG_DONTWAIT );
    if ( m <= 0 ) break;
    memcpy ( buf, newer, ( size_t ) m );
    n = m;
    if ( staleDropped++ == 0 )
      fprintf ( stderr, "[SITL] skipped a late physics reply (backend stalled); staying in lockstep\n" );
  }
  buf [ n ] = '\0';

  sitlJsonState_t s;
  if ( ! sitlJsonParse ( buf, &s ) ) {
    fprintf ( stderr, "[SITL] ignoring malformed JSON state: %.120s\n", buf );
    return false;
  }

  /*
   * Advance the firmware clock by the physics dt. Using the dt (not the
   * absolute timestamp) keeps time monotonic across firmware delay() calls and
   * physics restarts.
   */
  if ( haveState ) {
    double dt = s.timestamp_s - lastState.timestamp_s;
    if ( dt < 0 ) {
      fprintf ( stderr, "[SITL] physics time went backwards (%.3f -> %.3f s): backend restarted\n",
                lastState.timestamp_s, s.timestamp_s );
    } else if ( dt > 0 ) {
      sitlClockAdvance ( ( uint64_t ) llround ( dt * 1e6 ) );
    }
  }
  lastState = s;
  haveState = true;
  frameCount++;
  sitlJsonStateToSensors ( &s );
  return true;
}
