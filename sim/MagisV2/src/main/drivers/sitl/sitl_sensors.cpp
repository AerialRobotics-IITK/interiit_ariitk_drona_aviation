/*
 * MagisV2 SITL: simulated sensor drivers.
 *
 * Replaces the PRIMUS_X2_v1 chip drivers while keeping their public functions,
 * so sensors/initialisation.cpp, sensors/barometer.cpp and sensors/battery.cpp
 * run unmodified:
 *   accgyro_mpu.cpp + accgyro_icm20948.cpp  (ICM20948 acc/gyro)
 *   compass_ak09916.cpp                     (AK09916 magnetometer)
 *   barometer_icp10111.cpp                  (ICP-10111 barometer)
 *   ina219.c                                (INA219 battery monitor)
 *
 * Each driver reports the same raw units as the real chip, using the scale
 * factors the firmware assumes, from the shared sitlSensors state.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <math.h>
#include <string.h>

#include "platform.h"
#include "common/axis.h"
#include "drivers/system.h"
#include "drivers/exti.h"
#include "drivers/sensor.h"
#include "drivers/accgyro.h"
#include "drivers/accgyro_mpu.h"
#include "drivers/accgyro_icm20948.h"
#include "drivers/compass.h"
#include "drivers/compass_ak09916.h"
#include "drivers/barometer.h"
#include "drivers/barometer_icp10111.h"
#include "drivers/ina219.h"
#include "drivers/sitl/sitl.h"

/* Scale factors matching the real drivers. */
#define SITL_ACC_LSB_PER_G      4096.0f     // acc_1G = 512 * 8 (icm20948AccInit)
/*
 * Gyro: emulate the hardware, not the driver's scale. icm20948GyroInit writes
 * GYRO_CONFIG_1 = 0x1F (bank 2): GYRO_FS_SEL = 3, +-2000 dps, 16.4 LSB/dps.
 * The driver still uses gyro->scale = 1/131 (the +-250 dps value), so on a real
 * Pluto the firmware sees body rates 8x smaller than true, and its PID/IMU gains
 * are tuned with that. The SITL reproduces it: raw = dps * 16.4, scale 1/131.
 */
#define SITL_GYRO_LSB_PER_DPS   16.4f       // sensor output at FS_SEL = 3 (+-2000 dps)
#define SITL_GYRO_FW_SCALE      ( 1.0f / 131.0f )    // accgyro_icm20948.cpp gyro->scale
#define SITL_MAG_LSB_PER_GAUSS  666.667f    // AK09916: 0.15 uT/LSB
#define SITL_BARO_PERIOD_MS     7u          // ICP-10111 NORMAL measurement time

sitlSensorState_t sitlSensors;

void sitlSensorsSetDefaults ( void ) {
  memset ( &sitlSensors, 0, sizeof ( sitlSensors ) );
  /* Level and at rest, in sensor axes. */
  sitlSensors.accel_g [ Z ]   = 1.0f;
  /* A plausible static field; direction is validated against Gazebo in Phase 2. */
  sitlSensors.mag_gauss [ X ] = 0.20f;
  sitlSensors.mag_gauss [ Z ] = 0.40f;
  sitlSensors.pressure_pa     = 101325.0f;
  sitlSensors.temperature_c   = 25.0f;
  sitlSensors.vbat_v          = 3.9f;
  sitlSensors.current_a       = 0.0f;
}

__attribute__ ( ( constructor ) ) static void sitlSensorsCtor ( void ) {
  sitlSensorsSetDefaults ( );
}

static int16_t toRaw ( float value, float scale ) {
  float v = roundf ( value * scale );
  if ( v > 32767.0f ) v = 32767.0f;
  if ( v < -32768.0f ) v = -32768.0f;
  return ( int16_t ) v;
}

/* -------------------------------------------------------------------------- */
/* accgyro_mpu.h                                                               */
/* -------------------------------------------------------------------------- */

mpuDetectionResult_t mpuDetectionResult;
mpuConfiguration_t mpuConfiguration;

mpuDetectionResult_t *detectMpu ( const extiConfig_t *configToUse ) {
  ( void ) configToUse;
  memset ( &mpuConfiguration, 0, sizeof ( mpuConfiguration ) );
  mpuDetectionResult.sensor     = MPU_ICM_20948;
  mpuDetectionResult.resolution = MPU_FULL_RESOLUTION;
  return &mpuDetectionResult;
}

void configureMPUDataReadyInterruptHandling ( void ) {
}

void mpuIntExtiInit ( void ) {
}

uint8_t determineMPULPF ( uint16_t lpf ) {
  ( void ) lpf;
  return INV_FILTER_42HZ;
}

bool mpuAccRead ( int16_t *accData ) {
  for ( int i = 0; i < 3; i++ ) accData [ i ] = toRaw ( sitlSensors.accel_g [ i ], SITL_ACC_LSB_PER_G );
  return true;
}

bool mpuGyroRead ( int16_t *gyroADC ) {
  for ( int i = 0; i < 3; i++ ) gyroADC [ i ] = toRaw ( sitlSensors.gyro_dps [ i ], SITL_GYRO_LSB_PER_DPS );
  return true;
}

/* -------------------------------------------------------------------------- */
/* accgyro_icm20948.h                                                          */
/* -------------------------------------------------------------------------- */

bool icm20948AccDetect ( acc_t *acc ) {
  acc->init = icm20948AccInit;
  acc->read = mpuAccRead;
  return true;
}

bool icm20948GyroDetect ( gyro_t *gyro ) {
  gyro->init  = icm20948GyroInit;
  gyro->read  = mpuGyroRead;
  gyro->scale = SITL_GYRO_FW_SCALE;
  return true;
}

void icm20948AccInit ( void ) {
  acc_1G = ( uint16_t ) SITL_ACC_LSB_PER_G;
}

void icm20948GyroInit ( uint16_t lpf ) {
  ( void ) lpf;
}

/* -------------------------------------------------------------------------- */
/* compass_ak09916.h                                                           */
/* -------------------------------------------------------------------------- */

bool ak09916Detect ( mag_t *mag ) {
  mag->init = ( sensorInitFuncPtr ) ak09916Init;
  mag->read = ( sensorReadFuncPtr ) ak09916Read;
  return true;
}

bool ak09916Init ( void ) {
  return true;
}

bool ak09916Read ( int16_t *magData ) {
  for ( int i = 0; i < 3; i++ ) magData [ i ] = toRaw ( sitlSensors.mag_gauss [ i ], SITL_MAG_LSB_PER_GAUSS );
  return true;
}

/* -------------------------------------------------------------------------- */
/* barometer_icp10111.h                                                        */
/* -------------------------------------------------------------------------- */

uint32_t baroRead = 0;

static uint32_t baroMeasStartMs;

static uint32_t sitlBaroMeasureStart ( mmode mode ) {
  ( void ) mode;
  baroMeasStartMs = millis ( );
  return SITL_BARO_PERIOD_MS;
}

/* Matches icp10111_read(): ctime is in ms, true once a measurement is ready. */
static bool sitlBaroRead ( uint32_t ctime, float *pressure, float *temperature ) {
  if ( ( uint32_t ) ( ctime - baroMeasStartMs ) < SITL_BARO_PERIOD_MS ) return false;
  *pressure    = sitlSensors.pressure_pa;
  *temperature = sitlSensors.temperature_c;
  baroRead++;
  return true;
}

static void sitlBaroCalculate ( float *pressure, float *temperature, uint32_t P, uint32_t T ) {
  ( void ) P;
  ( void ) T;
  *pressure    = sitlSensors.pressure_pa;
  *temperature = sitlSensors.temperature_c;
}

bool icp10111Detect ( baro_t *baro ) {
  baro->measurment_start = sitlBaroMeasureStart;
  baro->read             = sitlBaroRead;
  baro->calculate        = sitlBaroCalculate;
  sitlBaroMeasureStart ( NORMAL );
  return true;
}

/* -------------------------------------------------------------------------- */
/* ina219.h                                                                    */
/* -------------------------------------------------------------------------- */

bool INA219_Init ( void ) {
  return true;
}

/* Same units as the real driver: ((reg >> 3) * 4) / 100, i.e. 0.1 V. */
uint16_t bus_voltage ( void ) {
  float v = sitlSensors.vbat_v * 10.0f;
  return v > 0.0f ? ( uint16_t ) lroundf ( v ) : 0;
}

/* Inverse of battery.cpp: mA = (shunt / 10) / INA219_SHUNT_RESISTOR_MILLIOHM. */
int16_t shunt_voltage ( void ) {
  return ( int16_t ) lroundf ( sitlSensors.current_a * 1000.0f * 10.0f * INA219_SHUNT_RESISTOR_MILLIOHM );
}
