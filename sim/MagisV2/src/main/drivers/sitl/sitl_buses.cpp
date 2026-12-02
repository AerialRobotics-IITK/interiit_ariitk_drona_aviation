/*
 * MagisV2 SITL: I2C, SPI and SPI-flash buses with no devices attached.
 * Replaces bus_i2c_stm32f30x.c, bus_spi.c and flash_m25p16.cpp.
 *
 * Simulated sensors are provided at the driver level (sitl_sensors.cpp), so
 * any raw bus transaction (e.g. from the user I2C/SPI API) sees no device.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <string.h>

#include "platform.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_spi.h"
#include "drivers/flash_m25p16.h"

static uint16_t i2cErrorCount = 0;

/* ---- I2C ------------------------------------------------------------------ */

void i2cInit ( I2CDevice index ) {
  ( void ) index;
}

uint16_t i2cGetErrorCounter ( void ) {
  return i2cErrorCount;
}

static bool i2cNoDevice ( void ) {
  i2cErrorCount++;
  return false;
}

bool i2cWriteBuffer ( uint8_t addr_, uint8_t reg_, uint8_t len_, uint8_t *data ) {
  ( void ) addr_, ( void ) reg_, ( void ) len_, ( void ) data;
  return i2cNoDevice ( );
}

bool i2cWrite ( uint8_t addr_, uint8_t reg, uint8_t data ) {
  ( void ) addr_, ( void ) reg, ( void ) data;
  return i2cNoDevice ( );
}

uint8_t i2cRead ( uint8_t addr_, uint8_t reg, uint8_t len, uint8_t *buf ) {
  ( void ) addr_, ( void ) reg;
  memset ( buf, 0, len );
  return i2cNoDevice ( );
}

bool i2cWriteBuffer_v2 ( uint8_t addr_, uint16_t reg_, uint8_t len_, uint8_t *data ) {
  ( void ) addr_, ( void ) reg_, ( void ) len_, ( void ) data;
  return i2cNoDevice ( );
}

bool i2cWrite_v2 ( uint8_t addr_, uint16_t reg, uint8_t data ) {
  ( void ) addr_, ( void ) reg, ( void ) data;
  return i2cNoDevice ( );
}

uint8_t i2cRead_v2 ( uint8_t addr_, uint16_t reg, uint8_t len, uint8_t *buf ) {
  ( void ) addr_, ( void ) reg;
  memset ( buf, 0, len );
  return i2cNoDevice ( );
}

bool i2cWriteBufferwithoutregister ( uint8_t addr_, uint8_t len_, uint8_t *data ) {
  ( void ) addr_, ( void ) len_, ( void ) data;
  return i2cNoDevice ( );
}

bool i2cWritewithoutregister ( uint8_t addr_, uint8_t data ) {
  ( void ) addr_, ( void ) data;
  return i2cNoDevice ( );
}

uint8_t i2cReadwithoutregister ( uint8_t addr_, uint8_t len, uint8_t *buf ) {
  ( void ) addr_;
  memset ( buf, 0, len );
  return i2cNoDevice ( );
}

uint8_t i2cReadDevice ( uint8_t addr_, uint8_t len, uint8_t *buf ) {
  ( void ) addr_;
  memset ( buf, 0, len );
  return i2cNoDevice ( );
}

/* ---- SPI ------------------------------------------------------------------ */

bool spiInit ( SPI_TypeDef *instance ) {
  ( void ) instance;
  return true;
}

void spiSetDivisor ( SPI_TypeDef *instance, uint16_t divisor ) {
  ( void ) instance, ( void ) divisor;
}

uint8_t spiTransferByte ( SPI_TypeDef *instance, uint8_t in ) {
  ( void ) instance, ( void ) in;
  return 0xFF;    // floating MISO
}

bool spiTransfer ( SPI_TypeDef *instance, uint8_t *out, const uint8_t *in, int len ) {
  ( void ) instance, ( void ) in;
  if ( out ) memset ( out, 0xFF, ( size_t ) len );
  return true;
}

uint16_t spiGetErrorCounter ( SPI_TypeDef *instance ) {
  ( void ) instance;
  return 0;
}

void spiResetErrorCounter ( SPI_TypeDef *instance ) {
  ( void ) instance;
}

/* ---- M25P16 SPI flash: not fitted ------------------------------------------ */

static flashGeometry_t noFlashGeometry = { 0, 0, 0, 0, 0 };

bool m25p16_init ( ) {
  return false;
}

void m25p16_eraseSector ( uint32_t address ) {
  ( void ) address;
}

void m25p16_eraseCompletely ( ) {
}

void m25p16_pageProgram ( uint32_t address, const uint8_t *data, int length ) {
  ( void ) address, ( void ) data, ( void ) length;
}

void m25p16_pageProgramBegin ( uint32_t address ) {
  ( void ) address;
}

void m25p16_pageProgramContinue ( const uint8_t *data, int length ) {
  ( void ) data, ( void ) length;
}

void m25p16_pageProgramFinish ( ) {
}

int m25p16_readBytes ( uint32_t address, uint8_t *buffer, int length ) {
  ( void ) address, ( void ) buffer, ( void ) length;
  return 0;
}

bool m25p16_isReady ( ) {
  return true;
}

bool m25p16_waitForReady ( uint32_t timeoutMillis ) {
  ( void ) timeoutMillis;
  return true;
}

const flashGeometry_t *m25p16_getGeometry ( ) {
  return &noFlashGeometry;
}
