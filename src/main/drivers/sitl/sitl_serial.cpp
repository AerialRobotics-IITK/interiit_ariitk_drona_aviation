/*
 * MagisV2 SITL: UARTs exposed as TCP servers.
 * Replaces serial_uart.c and serial_uart_stm32f30x.c.
 *
 *   USART1 -> tcp://127.0.0.1:<base+1>  (default 5761, ESP / MSP / CRSF port)
 *   USART2 -> tcp://127.0.0.1:<base+2>  (default 5762)
 *   USART3 -> tcp://127.0.0.1:<base+3>  (default 5763)
 *
 * One client per port; a new connection replaces the previous one. Received
 * bytes go to the port's rx callback (serial RX protocols such as CRSF) or to
 * a ring buffer read through the normal serialPortVTable (MSP, CLI).
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "platform.h"
#include "drivers/serial.h"
#include "drivers/serial_uart.h"
#include "drivers/sitl/sitl.h"

#define SITL_UART_COUNT   3
#define SITL_RX_BUF_SIZE  1024u

typedef struct {
  uartPort_t uart;    // must be first: serialPort_t* is cast to this
  int index;
  int listenFd;
  int clientFd;
  uint8_t rxBuf [ SITL_RX_BUF_SIZE ];
  uint32_t rxHead;
  uint32_t rxTail;
} sitlUart_t;

static sitlUart_t sitlUarts [ SITL_UART_COUNT ];
static uint16_t basePort = 5760;

void sitlSerialSetBasePort ( uint16_t port ) {
  basePort = port;
}

static int setNonBlocking ( int fd ) {
  int flags = fcntl ( fd, F_GETFL, 0 );
  return fcntl ( fd, F_SETFL, flags | O_NONBLOCK );
}

static int openListenSocket ( uint16_t port ) {
  int fd = socket ( AF_INET, SOCK_STREAM, 0 );
  if ( fd < 0 ) return -1;
  int one = 1;
  setsockopt ( fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof ( one ) );
  struct sockaddr_in addr;
  memset ( &addr, 0, sizeof ( addr ) );
  addr.sin_family      = AF_INET;
  addr.sin_port        = htons ( port );
  addr.sin_addr.s_addr = htonl ( INADDR_LOOPBACK );
  if ( bind ( fd, ( struct sockaddr * ) &addr, sizeof ( addr ) ) < 0 || listen ( fd, 1 ) < 0 ) {
    /* A SITL without its MSP/RX port is unusable; fail loudly. */
    fprintf ( stderr, "[SITL] cannot listen on tcp port %u: %s (another SITL running? use --port)\n", port,
              strerror ( errno ) );
    exit ( 1 );
  }
  setNonBlocking ( fd );
  return fd;
}

static void rxPush ( sitlUart_t *u, uint8_t b ) {
  uint32_t next = ( u->rxHead + 1 ) % SITL_RX_BUF_SIZE;
  if ( next == u->rxTail ) return;    // overflow: drop, like a real UART
  u->rxBuf [ u->rxHead ] = b;
  u->rxHead              = next;
}

static void dropClient ( sitlUart_t *u ) {
  if ( u->clientFd >= 0 ) {
    close ( u->clientFd );
    u->clientFd = -1;
    fprintf ( stderr, "[SITL] UART%d client disconnected\n", u->index + 1 );
  }
}

static void servicePort ( sitlUart_t *u ) {
  /* Unopened slots are zero-initialised (fd 0 = stdin): skip them. */
  if ( u->uart.port.vTable == NULL || u->listenFd < 0 ) return;

  int fd = accept ( u->listenFd, NULL, NULL );
  if ( fd >= 0 ) {
    dropClient ( u );
    setNonBlocking ( fd );
    int one = 1;
    setsockopt ( fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof ( one ) );
    u->clientFd = fd;
    fprintf ( stderr, "[SITL] UART%d client connected\n", u->index + 1 );
  }

  if ( u->clientFd < 0 ) return;

  uint8_t buf [ 256 ];
  for ( ;; ) {
    ssize_t n = recv ( u->clientFd, buf, sizeof ( buf ), 0 );
    if ( n > 0 ) {
      for ( ssize_t i = 0; i < n; i++ ) {
        if ( u->uart.port.callback ) {
          u->uart.port.callback ( buf [ i ] );
        } else {
          rxPush ( u, buf [ i ] );
        }
      }
      continue;
    }
    if ( n == 0 || ( errno != EAGAIN && errno != EWOULDBLOCK ) ) dropClient ( u );
    break;
  }
}

void sitlSerialPoll ( void ) {
  for ( int i = 0; i < SITL_UART_COUNT; i++ ) servicePort ( &sitlUarts [ i ] );
}

/* ---- serialPortVTable ----------------------------------------------------- */

void uartWrite ( serialPort_t *instance, uint8_t ch ) {
  sitlUart_t *u = ( sitlUart_t * ) instance;
  if ( u->clientFd < 0 ) return;
  if ( send ( u->clientFd, &ch, 1, MSG_NOSIGNAL ) < 0 && errno != EAGAIN && errno != EWOULDBLOCK ) dropClient ( u );
}

uint8_t uartTotalRxBytesWaiting ( serialPort_t *instance ) {
  sitlUart_t *u = ( sitlUart_t * ) instance;
  uint32_t n    = ( u->rxHead + SITL_RX_BUF_SIZE - u->rxTail ) % SITL_RX_BUF_SIZE;
  return ( uint8_t ) ( n > 255 ? 255 : n );
}

uint8_t uartTotalTxBytesFree ( serialPort_t *instance ) {
  ( void ) instance;
  return 255;
}

uint8_t uartRead ( serialPort_t *instance ) {
  sitlUart_t *u = ( sitlUart_t * ) instance;
  if ( u->rxHead == u->rxTail ) return 0;
  uint8_t b = u->rxBuf [ u->rxTail ];
  u->rxTail = ( u->rxTail + 1 ) % SITL_RX_BUF_SIZE;
  return b;
}

void uartSetBaudRate ( serialPort_t *instance, uint32_t baudRate ) {
  instance->baudRate = baudRate;
}

bool isUartTransmitBufferEmpty ( serialPort_t *instance ) {
  ( void ) instance;
  return true;
}

void uartSetMode ( serialPort_t *instance, portMode_t mode ) {
  instance->mode = mode;
}

static const struct serialPortVTable sitlUartVTable = {
  uartWrite,
  uartTotalRxBytesWaiting,
  uartTotalTxBytesFree,
  uartRead,
  uartSetBaudRate,
  isUartTransmitBufferEmpty,
  uartSetMode,
};

serialPort_t *uartOpen ( USART_TypeDef *USARTx, serialReceiveCallbackPtr callback, uint32_t baudRate, portMode_t mode,
                         portOptions_t options ) {
  int index;
  if ( USARTx == USART1 )
    index = 0;
  else if ( USARTx == USART2 )
    index = 1;
  else if ( USARTx == USART3 )
    index = 2;
  else
    return NULL;

  sitlUart_t *u = &sitlUarts [ index ];
  if ( u->uart.port.vTable == NULL ) {
    u->index    = index;
    u->clientFd = -1;
    u->listenFd = openListenSocket ( ( uint16_t ) ( basePort + index + 1 ) );
    if ( u->listenFd >= 0 ) {
      fprintf ( stderr, "[SITL] UART%d -> tcp://127.0.0.1:%u\n", index + 1, basePort + index + 1 );
    }
  }
  u->rxHead              = u->rxTail = 0;
  u->uart.USARTx         = USARTx;
  u->uart.port.vTable    = &sitlUartVTable;
  u->uart.port.identifier = ( uint8_t ) index;
  u->uart.port.callback  = callback;
  u->uart.port.mode      = mode;
  u->uart.port.options   = options;
  u->uart.port.baudRate  = baudRate;
  return &u->uart.port;
}
