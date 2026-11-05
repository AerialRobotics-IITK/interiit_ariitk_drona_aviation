/*
 * MagisV2 SITL entry point.
 *
 * Runs the unmodified firmware init() / loop() on the host.
 *
 *   standalone (default): real-time clock, sensors report a level drone at rest
 *   --sim json[:HOST[:PORT]]: lockstep with an ArduPilot-JSON physics backend
 *                             (Gazebo MagisPlugin, tools/json_physics.py, ...)
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <execinfo.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "platform.h"
#include "common/axis.h"
#include "common/maths.h"
#include "drivers/system.h"
#include "drivers/sitl/sitl.h"
#include "sensors/sensors.h"
#include "drivers/sensor.h"
#include "drivers/accgyro.h"
#include "sensors/acceleration.h"
#include "rx/rx.h"
#include "io/rc_controls.h"
#include "config/runtime_config.h"
#include "mw.h"
#include "sitl/sitl_config.h"
#include "sitl/sitl_json.h"

void init ( void );    // main.cpp (C++ linkage)
extern "C" void loop ( void );

static volatile sig_atomic_t stopRequested = 0;

static void onSignal ( int sig ) {
  ( void ) sig;
  stopRequested = 1;
}

/* SIGQUIT (Ctrl-\\): dump a backtrace to find where the firmware is spinning. */
static void onQuit ( int sig ) {
  ( void ) sig;
  void *frames [ 32 ];
  int n = backtrace ( frames, 32 );
  fprintf ( stderr, "[SITL] backtrace (resolve with: addr2line -fCe magis_sitl <offset>):\n" );
  backtrace_symbols_fd ( frames, n, 2 );
}

static void usage ( const char *argv0 ) {
  fprintf ( stderr,
            "Usage: %s [options]\n"
            "  -I, --instance N         instance number: TCP base 5760+10N, JSON port 9002+10N\n"
            "  --sim json[:HOST[:PORT]] lockstep with an ArduPilot-JSON physics backend\n"
            "                           (default host 127.0.0.1, port 9002+10N)\n"
            "  --eeprom PATH   config storage file (default: eeprom.bin)\n"
            "  --port BASE     TCP base port; UARTn listens on BASE+n (default: 5760+10N)\n"
            "  --status SEC    print status every SEC seconds (default: 1, 0 = off)\n"
            "  --help\n",
            argv0 );
}

int main ( int argc, char **argv ) {
  double statusPeriodS = 1.0;
  int instance         = 0;
  int tcpBase          = -1;
  bool simJson         = false;
  char simHost [ 128 ] = "127.0.0.1";
  int simPort          = -1;

  for ( int i = 1; i < argc; i++ ) {
    if ( ! strcmp ( argv [ i ], "--eeprom" ) && i + 1 < argc ) {
      sitlFlashSetPath ( argv [ ++i ] );
    } else if ( ! strcmp ( argv [ i ], "--port" ) && i + 1 < argc ) {
      tcpBase = atoi ( argv [ ++i ] );
    } else if ( ( ! strcmp ( argv [ i ], "-I" ) || ! strcmp ( argv [ i ], "--instance" ) ) && i + 1 < argc ) {
      instance = atoi ( argv [ ++i ] );
    } else if ( ! strcmp ( argv [ i ], "--sim" ) && i + 1 < argc ) {
      /* json[:host[:port]] */
      char spec [ 192 ];
      snprintf ( spec, sizeof ( spec ), "%s", argv [ ++i ] );
      char *host = strchr ( spec, ':' );
      if ( strncmp ( spec, "json", 4 ) != 0 || ( spec [ 4 ] != '\0' && spec [ 4 ] != ':' ) ) {
        fprintf ( stderr, "unsupported --sim backend '%s' (expected json[:host[:port]])\n", spec );
        return 1;
      }
      simJson = true;
      if ( host ) {
        host++;
        char *port = strchr ( host, ':' );
        if ( port ) {
          *port++ = '\0';
          simPort = atoi ( port );
        }
        if ( *host ) snprintf ( simHost, sizeof ( simHost ), "%s", host );
      }
    } else if ( ! strcmp ( argv [ i ], "--status" ) && i + 1 < argc ) {
      statusPeriodS = atof ( argv [ ++i ] );
    } else {
      usage ( argv [ 0 ] );
      return strcmp ( argv [ i ], "--help" ) ? 1 : 0;
    }
  }

  signal ( SIGINT, onSignal );
  signal ( SIGTERM, onSignal );
  signal ( SIGQUIT, onQuit );
  setvbuf ( stdout, NULL, _IOLBF, 0 );

  sitlSerialSetBasePort ( ( uint16_t ) ( tcpBase >= 0 ? tcpBase : 5760 + 10 * instance ) );
  if ( simPort < 0 ) simPort = ( int ) SITL_JSON_DEFAULT_PORT + 10 * instance;

  /* Lockstep from the start: init()'s delays then cost no real time. */
  sitlClockSetMode ( simJson ? SITL_CLOCK_LOCKSTEP : SITL_CLOCK_REALTIME );
  sitlFlashLoad ( );

  fprintf ( stderr, "[SITL] MagisV2 %s (API %s) emulating %s, instance %d\n", __FW_VER__, __API_VER__,
            TARGET_BOARD_IDENTIFIER, instance );
  if ( simJson && ! sitlJsonOpen ( simHost, ( uint16_t ) simPort ) ) return 1;
  init ( );
  sitlSeedMagCalibration ( );
  fprintf ( stderr, "[SITL] init() complete, entering main loop\n" );

  uint32_t nextStatus     = millis ( );
  uint32_t lastWaitNotice = 0;
  bool linked             = false;
  int missedSteps         = 0;    // consecutive 100 ms timeouts
  while ( ! stopRequested ) {
    if ( simJson ) {
      /* Lockstep: one physics step per iteration; no step, no firmware time. */
      if ( ! sitlJsonStep ( 100 ) ) {
        sitlSerialPoll ( );
        /* Short stalls are normal (e.g. Gazebo pauses while spawning models). */
        if ( ++missedSteps == 10 && linked ) {
          fprintf ( stderr, "[SITL] physics backend stopped stepping (no reply for 1 s)\n" );
          linked = false;
        }
        uint32_t now = ( uint32_t ) time ( NULL );
        if ( ! linked && now != lastWaitNotice && now % 5 == 0 ) {
          fprintf ( stderr, "[SITL] waiting for physics backend on udp://%s:%d ...\n", simHost, simPort );
          lastWaitNotice = now;
        }
        continue;
      }
      missedSteps = 0;
      if ( ! linked ) {
        fprintf ( stderr, "[SITL] physics backend connected\n" );
        linked = true;
      }
    }
    sitlSerialPoll ( );
    loop ( );

    if ( statusPeriodS > 0 && ( int32_t ) ( millis ( ) - nextStatus ) >= 0 ) {
      nextStatus += ( uint32_t ) ( statusPeriodS * 1000.0 );
      fprintf ( stderr, "[SITL] t=%8.3fs armed=%d [ok_to_arm=%d calibrated=%d small_angle=%d arm_switch=%d] motors=%4u %4u %4u %4u\n",
                micros ( ) / 1e6, ARMING_FLAG ( ARMED ) ? 1 : 0, ARMING_FLAG ( OK_TO_ARM ) ? 1 : 0, isCalibrated ? 1 : 0,
                STATE ( SMALL_ANGLE ) ? 1 : 0, IS_RC_MODE_ACTIVE ( BOXARM ) ? 1 : 0, sitlMotorOutput [ 0 ],
                sitlMotorOutput [ 1 ], sitlMotorOutput [ 2 ], sitlMotorOutput [ 3 ] );
    }
    /* Standalone: loop() is non-blocking and gates itself on looptime; don't spin a core. */
    if ( ! simJson ) usleep ( 50 );
  }

  fprintf ( stderr, "[SITL] exiting\n" );
  return 0;
}
