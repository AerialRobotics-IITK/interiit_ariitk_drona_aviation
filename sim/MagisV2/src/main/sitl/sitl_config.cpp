/*
 * MagisV2 SITL: configuration helpers.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "platform.h"
#include "build_config.h"
#include "common/color.h"
#include "common/axis.h"
#include "common/maths.h"
#include "drivers/sensor.h"
#include "drivers/accgyro.h"
#include "drivers/compass.h"
#include "drivers/system.h"
#include "drivers/gpio.h"
#include "drivers/timer.h"
#include "drivers/pwm_rx.h"
#include "drivers/serial.h"
#include "sensors/sensors.h"
#include "sensors/gyro.h"
#include "sensors/compass.h"
#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/boardalignment.h"
#include "sensors/battery.h"
#include "io/beeper.h"
#include "io/serial.h"
#include "io/gimbal.h"
#include "io/escservo.h"
#include "io/rc_controls.h"
#include "io/rc_curves.h"
#include "io/ledstrip.h"
#include "io/gps.h"
#include "rx/rx.h"
#include "telemetry/telemetry.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/imu.h"
#include "flight/failsafe.h"
#include "flight/altitudehold.h"
#include "flight/navigation.h"
#include "config/runtime_config.h"
#include "config/config.h"
#include "config/config_profile.h"
#include "config/config_master.h"
#include "sitl/sitl_config.h"

/*
 * PRIMUS_X2_v1 defines MAG_ENFORCE: arming is refused until a magnetometer
 * calibration has been stored. The SITL magnetometer has no hard/soft-iron
 * error, so the result of a perfect calibration is known exactly: zero offset
 * and unity scale (10 = x1.0 in compass.cpp). Store that once, as a user
 * would after calibrating real hardware.
 */
bool sitlSeedMagCalibration ( void ) {
  bool needed = false;
  for ( int axis = 0; axis < 3; axis++ ) {
    if ( masterConfig.magScale.raw [ axis ] == 0 ) needed = true;
  }
  if ( ! needed ) return false;

  for ( int axis = 0; axis < 3; axis++ ) {
    masterConfig.magZero.raw [ axis ]  = 0;
    masterConfig.magScale.raw [ axis ] = 10;
  }
  writeEEPROM ( );
  readEEPROM ( );
  fprintf ( stderr, "[SITL] no magnetometer calibration stored: seeded ideal calibration (zero=0, scale=1.0)\n" );
  return true;
}
