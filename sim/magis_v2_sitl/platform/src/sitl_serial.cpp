/*
 * SITL replacement for the UART driver (firmware drivers/serial_uart*.c).
 *
 * On the Pluto, the ESP Wi-Fi module bridges a TCP socket (192.168.4.1:23) to
 * the flight controller's USART1 at 115200 baud, and the firmware's own MSP
 * parser (io/serial_msp.cpp) reads the bytes. Here USART1 is backed by a TCP
 * server socket, so MSP clients (plutocontrol, pluto_ros2_package, ...) connect
 * to the SITL exactly as they connect to the drone, only with a different
 * address/port.
 *
 * Bytes are moved between the socket and the UART ring buffers at the UART
 * baud rate, measured in virtual (simulation) time, so the firmware sees the
 * same byte arrival rate it sees through the real ESP link.
 *
 * ESP behaviour that is NOT public and therefore assumed: one TCP client at a
 * time; a new connection replaces the previous one.
 *
 * All other UARTs (USART2 is configured for GPS by default) are opened as
 * silent ports with no data.
 */
#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

extern "C" {
#include "platform.h"
#include "drivers/serial.h"
#include "drivers/serial_uart.h"
}

#include "sitl_hal.h"

namespace {

constexpr uint32_t kRxBufSize = 256;
constexpr uint32_t kTxBufSize = 256;

struct SitlUart {
  serialPort_t port;
  uint8_t rxBuf[kRxBufSize];
  uint8_t txBuf[kTxBufSize];
  bool tcp = false;  // true for USART1 (ESP link)
  bool open = false;
};

SitlUart g_uart[4];

int g_listen_fd  = -1;
int g_client_fd  = -1;
uint64_t g_last_poll_us = 0;
double g_rx_credit = 0.0, g_tx_credit = 0.0;
uint8_t g_sock_rx[4096];
size_t g_sock_rx_len = 0;
uint32_t g_baud = 115200;

uint32_t rx_count(const serialPort_t *s) {
  return (s->rxBufferHead - s->rxBufferTail + s->rxBufferSize) % s->rxBufferSize;
}
uint32_t tx_count(const serialPort_t *s) {
  return (s->txBufferHead - s->txBufferTail + s->txBufferSize) % s->txBufferSize;
}

void vWrite(serialPort_t *s, uint8_t ch) {
  uint32_t next = (s->txBufferHead + 1) % s->txBufferSize;
  if (next == s->txBufferTail) return;  // full: byte dropped (the MCU driver would overwrite)
  s->txBuffer[s->txBufferHead] = ch;
  s->txBufferHead = next;
}
uint8_t vRxWaiting(serialPort_t *s) { return static_cast<uint8_t>(rx_count(s) > 255 ? 255 : rx_count(s)); }
uint8_t vTxFree(serialPort_t *s) {
  uint32_t f = s->txBufferSize - 1 - tx_count(s);
  return static_cast<uint8_t>(f > 255 ? 255 : f);
}
uint8_t vRead(serialPort_t *s) {
  if (rx_count(s) == 0) return 0;
  uint8_t ch = s->rxBuffer[s->rxBufferTail];
  s->rxBufferTail = (s->rxBufferTail + 1) % s->rxBufferSize;
  return ch;
}
void vSetBaud(serialPort_t *s, uint32_t baud) { s->baudRate = baud; }
bool vTxEmpty(serialPort_t *s) { return tx_count(s) == 0; }
void vSetMode(serialPort_t *s, portMode_t mode) { s->mode = mode; }

const struct serialPortVTable kVTable = {vWrite, vRxWaiting, vTxFree, vRead, vSetBaud, vTxEmpty, vSetMode};

void rx_push(serialPort_t *s, uint8_t ch) {
  if (s->callback) { s->callback(ch); return; }
  uint32_t next = (s->rxBufferHead + 1) % s->rxBufferSize;
  if (next == s->rxBufferTail) return;  // overrun: byte lost, as on the MCU
  s->rxBuffer[s->rxBufferHead] = ch;
  s->rxBufferHead = next;
}

void close_client() {
  if (g_client_fd >= 0) {
    close(g_client_fd);
    g_client_fd = -1;
    sitl_log("MSP client disconnected");
  }
  g_sock_rx_len = 0;
}

void accept_clients() {
  if (g_listen_fd < 0) return;
  for (;;) {
    sockaddr_in a{};
    socklen_t al = sizeof(a);
    int fd = accept(g_listen_fd, reinterpret_cast<sockaddr *>(&a), &al);
    if (fd < 0) return;
    fcntl(fd, F_SETFL, O_NONBLOCK);
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    if (g_client_fd >= 0) {
      sitl_log("new MSP client replaces the previous one");
      close_client();
    }
    g_client_fd = fd;
    char ip[32];
    inet_ntop(AF_INET, &a.sin_addr, ip, sizeof(ip));
    sitl_log("MSP client connected from %s:%u", ip, ntohs(a.sin_port));
  }
}

}  // namespace

extern "C" bool sitl_serial_tcp_init(uint16_t port) {
  g_listen_fd = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(g_listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in a{};
  a.sin_family      = AF_INET;
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  a.sin_port        = htons(port);
  if (bind(g_listen_fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) != 0 || listen(g_listen_fd, 2) != 0) {
    sitl_log("cannot listen for MSP on TCP port %u: %s", port, std::strerror(errno));
    return false;
  }
  fcntl(g_listen_fd, F_SETFL, O_NONBLOCK);
  sitl_log("MSP (ESP emulation) listening on TCP port %u", port);
  return true;
}

extern "C" void sitl_serial_poll(void) {
  SitlUart &u = g_uart[1];
  if (!u.open) { g_last_poll_us = sitl_time_us; return; }
  accept_clients();

  double dt_s = (sitl_time_us - g_last_poll_us) * 1e-6;
  g_last_poll_us = sitl_time_us;
  double bytes_per_s = g_baud / 10.0;  // 8N1
  g_rx_credit += dt_s * bytes_per_s;
  g_tx_credit += dt_s * bytes_per_s;
  if (g_rx_credit > 64) g_rx_credit = 64;
  if (g_tx_credit > 64) g_tx_credit = 64;

  // socket -> local staging buffer
  if (g_client_fd >= 0 && g_sock_rx_len < sizeof(g_sock_rx)) {
    ssize_t n = recv(g_client_fd, g_sock_rx + g_sock_rx_len, sizeof(g_sock_rx) - g_sock_rx_len, 0);
    if (n > 0) g_sock_rx_len += static_cast<size_t>(n);
    else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) close_client();
  }
  // staging -> UART RX at baud rate
  size_t consumed = 0;
  while (consumed < g_sock_rx_len && g_rx_credit >= 1.0) {
    rx_push(&u.port, g_sock_rx[consumed++]);
    g_rx_credit -= 1.0;
  }
  if (consumed) {
    std::memmove(g_sock_rx, g_sock_rx + consumed, g_sock_rx_len - consumed);
    g_sock_rx_len -= consumed;
  }
  // UART TX -> socket at baud rate
  uint8_t out[128];
  size_t no = 0;
  while (tx_count(&u.port) && g_tx_credit >= 1.0 && no < sizeof(out)) {
    out[no++] = u.port.txBuffer[u.port.txBufferTail];
    u.port.txBufferTail = (u.port.txBufferTail + 1) % u.port.txBufferSize;
    g_tx_credit -= 1.0;
  }
  if (no && g_client_fd >= 0) {
    ssize_t w = send(g_client_fd, out, no, MSG_NOSIGNAL);
    if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK) close_client();
  }
}

extern "C" serialPort_t *uartOpen(USART_TypeDef *USARTx, serialReceiveCallbackPtr callback, uint32_t baudRate,
                                  portMode_t mode, portOptions_t options) {
  int idx = (USARTx == USART1) ? 1 : (USARTx == USART2) ? 2 : (USARTx == USART3) ? 3 : 0;
  if (idx == 0) return nullptr;
  SitlUart &u = g_uart[idx];
  std::memset(&u.port, 0, sizeof(u.port));
  u.port.vTable       = &kVTable;
  u.port.mode         = mode;
  u.port.options      = options;
  u.port.baudRate     = baudRate;
  u.port.rxBuffer     = u.rxBuf;
  u.port.txBuffer     = u.txBuf;
  u.port.rxBufferSize = kRxBufSize;
  u.port.txBufferSize = kTxBufSize;
  u.port.callback     = callback;
  u.tcp               = (idx == 1);
  u.open              = true;
  if (idx == 1) g_baud = baudRate ? baudRate : 115200;
  sitl_log("USART%d opened at %u baud%s", idx, baudRate, idx == 1 ? " (TCP / ESP link)" : " (no device attached)");
  return &u.port;
}
