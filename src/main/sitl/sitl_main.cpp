/*
 * MagisV2 SITL entry point.
 *
 * Runs the unmodified firmware init() / loop() on the host. In Phase 1 the
 * clock is real time and sensors report a level, stationary drone; the
 * Gazebo lockstep link is added in Phase 2.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <execinfo.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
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
            "  --eeprom PATH   config storage file (default: eeprom.bin)\n"
            "  --port BASE     TCP base port; UARTn listens on BASE+n (default: 5760)\n"
            "  --status SEC    print status every SEC seconds (default: 1, 0 = off)\n"
            "  --help\n",
            argv0 );
}

int main ( int argc, char **argv ) {
  double statusPeriodS = 1.0;

  for ( int i = 1; i < argc; i++ ) {
    if ( ! strcmp ( argv [ i ], "--eeprom" ) && i + 1 < argc ) {
      sitlFlashSetPath ( argv [ ++i ] );
    } else if ( ! strcmp ( argv [ i ], "--port" ) && i + 1 < argc ) {
      sitlSerialSetBasePort ( ( uint16_t ) atoi ( argv [ ++i ] ) );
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

  sitlClockSetMode ( SITL_CLOCK_REALTIME );
  sitlFlashLoad ( );

  fprintf ( stderr, "[SITL] MagisV2 %s (API %s) emulating %s\n", __FW_VER__, __API_VER__, TARGET_BOARD_IDENTIFIER );
  init ( );
  sitlSeedMagCalibration ( );
  fprintf ( stderr, "[SITL] init() complete, entering main loop\n" );

  uint32_t nextStatus = millis ( );
  while ( ! stopRequested ) {
    sitlSerialPoll ( );
    loop ( );

    if ( statusPeriodS > 0 && ( int32_t ) ( millis ( ) - nextStatus ) >= 0 ) {
      nextStatus += ( uint32_t ) ( statusPeriodS * 1000.0 );
      fprintf ( stderr, "[SITL] t=%8.3fs armed=%d [ok_to_arm=%d calibrated=%d small_angle=%d arm_switch=%d] motors=%4u %4u %4u %4u\n",
                micros ( ) / 1e6, ARMING_FLAG ( ARMED ) ? 1 : 0, ARMING_FLAG ( OK_TO_ARM ) ? 1 : 0, isCalibrated ? 1 : 0,
                STATE ( SMALL_ANGLE ) ? 1 : 0, IS_RC_MODE_ACTIVE ( BOXARM ) ? 1 : 0, sitlMotorOutput [ 0 ],
                sitlMotorOutput [ 1 ], sitlMotorOutput [ 2 ], sitlMotorOutput [ 3 ] );
    }
    /* loop() is non-blocking and gates itself on looptime; don't spin a core. */
    usleep ( 50 );
  }

  fprintf ( stderr, "[SITL] exiting\n" );
  return 0;
}
