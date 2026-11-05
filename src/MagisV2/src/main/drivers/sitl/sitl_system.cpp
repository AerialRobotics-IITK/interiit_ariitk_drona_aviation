/*
 * MagisV2 SITL: emulated peripheral memory, virtual clock and system functions.
 * Replaces drivers/system.c, drivers/system_stm32f30x.c and the target's
 * system_stm32f30x.c (SetSysClock/SystemInit).
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "platform.h"
#include "drivers/system.h"
#include "drivers/sitl/sitl.h"

/* -------------------------------------------------------------------------- */
/* Emulated peripheral / memory regions                                        */
/* -------------------------------------------------------------------------- */

/*
 * The StdPeriph library and the firmware dereference fixed MCU addresses
 * (GPIOx, TIMx, RCC, SCB, SysTick, flash, unique ID...). In SITL those address
 * ranges are mapped as ordinary zero-filled memory so the accesses succeed and
 * do nothing. All ranges are below 4 GB, which a 64-bit Linux process does not
 * otherwise use.
 */
typedef struct {
  uintptr_t base;
  size_t size;
  const char *name;
} sitlRegion_t;

static const sitlRegion_t sitlRegions [] = {
  { 0x08000000u, 0x00040000u, "flash (256K)" },
  { 0x1FFFF000u, 0x00001000u, "system memory / unique ID" },
  { 0x20000000u, 0x00010000u, "SRAM" },
  { 0x40000000u, 0x00030000u, "APB1/APB2/AHB1 peripherals" },
  { 0x48000000u, 0x00002000u, "AHB2 (GPIO)" },
  { 0x50000000u, 0x00001000u, "AHB3 (ADC)" },
  { 0xE0000000u, 0x00100000u, "Cortex-M private peripherals" },
};

static bool sitlMemoryMapped = false;

void sitlMapPeripheralMemory ( void ) {
  if ( sitlMemoryMapped ) return;
  long page = sysconf ( _SC_PAGESIZE );
  for ( const sitlRegion_t &r : sitlRegions ) {
    uintptr_t base = r.base & ~( uintptr_t ) ( page - 1 );
    size_t size    = ( r.size + ( r.base - base ) + ( size_t ) page - 1 ) & ~( size_t ) ( page - 1 );
    void *p        = mmap ( ( void * ) base, size, PROT_READ | PROT_WRITE,
                            MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0 );
    if ( p == MAP_FAILED || ( uintptr_t ) p != base ) {
      fprintf ( stderr, "[SITL] cannot map %s at 0x%08lx: %s\n", r.name, ( unsigned long ) base, strerror ( errno ) );
      exit ( 1 );
    }
  }
  /* Erased flash reads as 0xFF on the real part. */
  memset ( ( void * ) 0x08000000u, 0xFF, 0x00040000u );
  /* Deterministic fake chip unique ID. */
  *( volatile uint32_t * ) 0x1FFFF7ACu = 0x5117u;
  *( volatile uint32_t * ) 0x1FFFF7B0u = 0x4D414749u;    // "MAGI"
  *( volatile uint32_t * ) 0x1FFFF7B4u = 0x53563200u;    // "SV2"
  sitlMemoryMapped = true;
}

/* Must run before any C++ static constructor could touch a "register". */
__attribute__ ( ( constructor ( 101 ) ) ) static void sitlEarlyInit ( void ) {
  sitlMapPeripheralMemory ( );
}

/* -------------------------------------------------------------------------- */
/* Virtual clock                                                               */
/* -------------------------------------------------------------------------- */

static sitlClockMode_e clockMode = SITL_CLOCK_REALTIME;
static uint64_t lockstepMicros   = 0;
static uint64_t realtimeOrigin   = 0;

static uint64_t hostMonotonicMicros ( void ) {
  struct timespec ts;
  clock_gettime ( CLOCK_MONOTONIC, &ts );
  return ( uint64_t ) ts.tv_sec * 1000000u + ( uint64_t ) ts.tv_nsec / 1000u;
}

void sitlClockSetMode ( sitlClockMode_e mode ) {
  if ( mode == SITL_CLOCK_LOCKSTEP && clockMode == SITL_CLOCK_REALTIME ) {
    lockstepMicros = sitlClockMicros64 ( );    // continue from current time
  }
  clockMode = mode;
}

sitlClockMode_e sitlClockGetMode ( void ) {
  return clockMode;
}

uint64_t sitlClockMicros64 ( void ) {
  if ( clockMode == SITL_CLOCK_LOCKSTEP ) return lockstepMicros;
  if ( realtimeOrigin == 0 ) realtimeOrigin = hostMonotonicMicros ( );
  /* Start at 1 s so "time since boot" arithmetic never sees zero. */
  return hostMonotonicMicros ( ) - realtimeOrigin + 1000000u;
}

void sitlClockSetMicros ( uint64_t us ) {
  if ( us > lockstepMicros ) lockstepMicros = us;
}

void sitlClockAdvance ( uint64_t us ) {
  lockstepMicros += us;
}

/* -------------------------------------------------------------------------- */
/* drivers/system.h                                                            */
/* -------------------------------------------------------------------------- */

uint32_t cachedRccCsrValue = 0;
uint32_t hse_value         = 8000000;
extern "C" {
uint32_t SystemCoreClock = 72000000;
}

uint32_t micros ( void ) {
  return ( uint32_t ) sitlClockMicros64 ( );
}

uint32_t millis ( void ) {
  return ( uint32_t ) ( sitlClockMicros64 ( ) / 1000u );
}

void delayMicroseconds ( uint32_t us ) {
  if ( clockMode == SITL_CLOCK_LOCKSTEP ) {
    /* Busy-waits inside the firmware must not deadlock the simulation. */
    sitlClockAdvance ( us );
    return;
  }
  uint64_t end = sitlClockMicros64 ( ) + us;
  if ( us > 200 ) usleep ( us - 100 );
  while ( sitlClockMicros64 ( ) < end ) {
  }
}

void delay ( uint32_t ms ) {
  delayMicroseconds ( ms * 1000u );
}

void systemInit ( void ) {
  sitlMapPeripheralMemory ( );
}

void systemReset ( void ) {
  fprintf ( stderr, "[SITL] systemReset() requested, exiting\n" );
  fflush ( NULL );
  exit ( 0 );
}

void systemResetToBootloader ( void ) {
  fprintf ( stderr, "[SITL] systemResetToBootloader() requested, exiting\n" );
  fflush ( NULL );
  exit ( 0 );
}

bool isMPUSoftReset ( void ) {
  return false;
}

void enableGPIOPowerUsageAndNoiseReductions ( void ) {
}

void registerExtiCallbackHandler ( IRQn_Type irqn, extiCallbackHandlerFunc *fn ) {
  ( void ) irqn;
  ( void ) fn;
}

void unregisterExtiCallbackHandler ( IRQn_Type irqn, extiCallbackHandlerFunc *fn ) {
  ( void ) irqn;
  ( void ) fn;
}

static const char *const failureNames [] = {
  "DEVELOPER", "MISSING_ACC", "ACC_INCOMPATIBLE", "INVALID_EEPROM_CONTENTS",
  "FLASH_WRITE_FAILED", "BARO", "EXTCLCK", "INA219", "BARO_DRIFT", "PAW3903", "VL53L1X",
};

/* On hardware this blinks the LEDs forever; in SITL report and stop. */
void failureMode ( uint16_t mode ) {
  fprintf ( stderr, "[SITL] failureMode(0x%04x):", mode );
  for ( unsigned i = 0; i < sizeof ( failureNames ) / sizeof ( failureNames [ 0 ] ); i++ ) {
    if ( mode & ( 1u << i ) ) fprintf ( stderr, " %s", failureNames [ i ] );
  }
  fprintf ( stderr, "\n" );
  fflush ( NULL );
  exit ( 2 );
}

/* -------------------------------------------------------------------------- */
/* target system_stm32f30x.c                                                   */
/* -------------------------------------------------------------------------- */

extern "C" {

void SystemInit ( void ) {
}

void SystemCoreClockUpdate ( void ) {
}

/* Returns 0 on success; 1 means "external crystal failed" to main.cpp. */
uint32_t SetSysClock ( void ) {
  return 0;
}

}    // extern "C"

/* -------------------------------------------------------------------------- */
/* Peripheral status-flag emulation                                            */
/* -------------------------------------------------------------------------- */

/*
 * Zero-filled register memory never sets hardware status bits, so code that
 * busy-waits on them would hang. These StdPeriph calls are wrapped at link
 * time (-Wl,--wrap=...) to report what the real peripheral reports once it
 * has finished: ADC ready, calibration complete.
 */
extern "C" {

FlagStatus __real_ADC_GetFlagStatus ( ADC_TypeDef *ADCx, uint32_t ADC_FLAG );
FlagStatus __wrap_ADC_GetFlagStatus ( ADC_TypeDef *ADCx, uint32_t ADC_FLAG ) {
  if ( ADC_FLAG == ADC_FLAG_RDY ) return SET;
  return __real_ADC_GetFlagStatus ( ADCx, ADC_FLAG );
}

FlagStatus __wrap_ADC_GetCalibrationStatus ( ADC_TypeDef *ADCx ) {
  ( void ) ADCx;
  return RESET;    // calibration finished
}

}    // extern "C"
