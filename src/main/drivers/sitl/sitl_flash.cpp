/*
 * MagisV2 SITL: file-backed internal flash (configuration storage).
 * Replaces the StdPeriph stm32f30x_flash.c functions used by config.cpp.
 *
 * The 256 KB flash region at 0x08000000 is plain memory (sitl_system.cpp).
 * Writes go to that memory; the image is saved to disk on FLASH_Lock() and
 * loaded at startup by sitlFlashLoad(), so settings persist across runs.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <stdio.h>
#include <string.h>

#include "platform.h"
#include "drivers/sitl/sitl.h"

#define SITL_FLASH_BASE      0x08000000u
#define SITL_FLASH_SIZE      ( FLASH_SIZE * 1024u )
#define SITL_FLASH_PAGE_SIZE 0x800u

static char flashPath [ 512 ] = "eeprom.bin";

void sitlFlashSetPath ( const char *path ) {
  snprintf ( flashPath, sizeof ( flashPath ), "%s", path );
}

void sitlFlashLoad ( void ) {
  sitlMapPeripheralMemory ( );
  FILE *f = fopen ( flashPath, "rb" );
  if ( ! f ) {
    fprintf ( stderr, "[SITL] %s not found, starting with default config\n", flashPath );
    return;
  }
  size_t n = fread ( ( void * ) SITL_FLASH_BASE, 1, SITL_FLASH_SIZE, f );
  fclose ( f );
  fprintf ( stderr, "[SITL] loaded %zu bytes of config from %s\n", n, flashPath );
}

static void sitlFlashSave ( void ) {
  FILE *f = fopen ( flashPath, "wb" );
  if ( ! f ) {
    fprintf ( stderr, "[SITL] cannot write %s\n", flashPath );
    return;
  }
  fwrite ( ( const void * ) SITL_FLASH_BASE, 1, SITL_FLASH_SIZE, f );
  fclose ( f );
}

static bool inFlash ( uint32_t address, uint32_t len ) {
  return address >= SITL_FLASH_BASE && address + len <= SITL_FLASH_BASE + SITL_FLASH_SIZE;
}

extern "C" {

void FLASH_Unlock ( void ) {
}

void FLASH_Lock ( void ) {
  sitlFlashSave ( );
}

void FLASH_ClearFlag ( uint32_t FLASH_FLAG ) {
  ( void ) FLASH_FLAG;
}

FLASH_Status FLASH_ErasePage ( uint32_t Page_Address ) {
  uint32_t page = Page_Address & ~( SITL_FLASH_PAGE_SIZE - 1 );
  if ( ! inFlash ( page, SITL_FLASH_PAGE_SIZE ) ) return FLASH_ERROR_PROGRAM;
  memset ( ( void * ) ( uintptr_t ) page, 0xFF, SITL_FLASH_PAGE_SIZE );
  return FLASH_COMPLETE;
}

FLASH_Status FLASH_ProgramWord ( uint32_t Address, uint32_t Data ) {
  if ( ! inFlash ( Address, 4 ) ) return FLASH_ERROR_PROGRAM;
  memcpy ( ( void * ) ( uintptr_t ) Address, &Data, 4 );
  return FLASH_COMPLETE;
}

FLASH_Status FLASH_ProgramHalfWord ( uint32_t Address, uint16_t Data ) {
  if ( ! inFlash ( Address, 2 ) ) return FLASH_ERROR_PROGRAM;
  memcpy ( ( void * ) ( uintptr_t ) Address, &Data, 2 );
  return FLASH_COMPLETE;
}

}    // extern "C"
