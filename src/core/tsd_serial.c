/* tsd_serial.c -- see tsd_serial.h. Core C: no mruby, no Spinel.
 *
 * Builds on Linux and macOS (and should on the BSDs). The settings are those
 * of `stty raw -echo` with no flow control, done by hand rather than with
 * cfmakeraw(), which is not POSIX.
 */

/* B460800 and the other rates past 38400, and CRTSCTS, are extensions: glibc
 * shows them with _DEFAULT_SOURCE, macOS with _DARWIN_C_SOURCE. They must
 * come before the first include, also when the build asks for strict C99. */
#if defined(__linux__) && !defined(_DEFAULT_SOURCE)
#define _DEFAULT_SOURCE
#endif
#if defined(__APPLE__) && !defined(_DARWIN_C_SOURCE)
#define _DARWIN_C_SOURCE
#endif
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "tsd_serial.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#if defined(__APPLE__)
#include <IOKit/serial/ioss.h>   /* IOSSIOSPEED: rates that macOS has no B constant for */
#endif

struct tsd_serial {
  int   fd;         /* -1 once closed */
  long  baudrate;
  char *path;
};

/* ---- the last-error record ---- */

static struct {
  long kind;
  long err;
  char message[512];
} last_error;

long tsd_last_error_kind(void) { return last_error.kind; }
long tsd_last_error_errno(void) { return last_error.err; }
const char *tsd_last_error_message(void) { return last_error.message; }

/* Record a failure and return -1. */
static long fail(long kind, int err, const char *format, ...) {
  va_list ap;
  va_start(ap, format);
  vsnprintf(last_error.message, sizeof(last_error.message), format, ap);
  va_end(ap);
  last_error.kind = kind;
  last_error.err = err;
  return -1;
}

/* Record a failed system call, from errno. */
static long fail_errno(const char *path, const char *what) {
  int err = errno;
  const char *hint = "";
  if (strcmp(what, "open") == 0) {
#if defined(__linux__)
    if (err == EACCES) hint = " (the user needs the dialout group, or root)";
#endif
    if (err == EBUSY) hint = " (another program has it open)";
    return fail(TSD_ERROR_IO, err, "%s: %s%s", path, strerror(err), hint);
  }
  return fail(TSD_ERROR_IO, err, "%s: %s: %s", path, what, strerror(err));
}

/* ---- the clock ---- */

double tsd_clock_now(void) {
  struct timespec ts;
  if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
    fail(TSD_ERROR_IO, errno, "clock_gettime(CLOCK_MONOTONIC): %s", strerror(errno));
    return -1.0;
  }
  /* A division and an addition: there is no multiply-add for a compiler to
   * fuse, so mruby's build (-O3) and spin's (cc -O2) give the same double.
   * It holds a time to a microsecond for centuries of uptime. */
  return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

/* ---- rates ---- */

/* The B constant for a rate, where the system names one. */
static int speed_constant(long baud, speed_t *out) {
  switch (baud) {
  case 50: *out = B50; return 1;
  case 75: *out = B75; return 1;
  case 110: *out = B110; return 1;
  case 134: *out = B134; return 1;
  case 150: *out = B150; return 1;
  case 200: *out = B200; return 1;
  case 300: *out = B300; return 1;
  case 600: *out = B600; return 1;
  case 1200: *out = B1200; return 1;
  case 1800: *out = B1800; return 1;
  case 2400: *out = B2400; return 1;
  case 4800: *out = B4800; return 1;
  case 9600: *out = B9600; return 1;
  case 19200: *out = B19200; return 1;
  case 38400: *out = B38400; return 1;
#ifdef B57600
  case 57600: *out = B57600; return 1;
#endif
#ifdef B115200
  case 115200: *out = B115200; return 1;
#endif
#ifdef B230400
  case 230400: *out = B230400; return 1;
#endif
#ifdef B460800
  case 460800: *out = B460800; return 1;
#endif
#ifdef B500000
  case 500000: *out = B500000; return 1;
#endif
#ifdef B576000
  case 576000: *out = B576000; return 1;
#endif
#ifdef B921600
  case 921600: *out = B921600; return 1;
#endif
#ifdef B1000000
  case 1000000: *out = B1000000; return 1;
#endif
#ifdef B1500000
  case 1500000: *out = B1500000; return 1;
#endif
#ifdef B2000000
  case 2000000: *out = B2000000; return 1;
#endif
  default: return 0;
  }
}

/* Apply the settings in `tio` at `baud`. 0, or -1 with the error recorded. */
static long set_line(int fd, struct termios *tio, long baud, const char *path) {
  speed_t speed;
  if (speed_constant(baud, &speed)) {
    cfsetispeed(tio, speed);
    cfsetospeed(tio, speed);
    if (tcsetattr(fd, TCSANOW, tio) != 0) return fail_errno(path, "tcsetattr");
    /* tcsetattr succeeds when it made any of the changes, so read back the
     * one a driver might refuse. */
    struct termios now;
    if (tcgetattr(fd, &now) != 0) return fail_errno(path, "tcgetattr");
    if (cfgetospeed(&now) != speed) {
      return fail(TSD_ERROR_ARGUMENT, 0, "%s: the device did not take %ld baud", path, baud);
    }
    return 0;
  }
#if defined(__APPLE__) && defined(IOSSIOSPEED)
  /* macOS names no rate past 230400, but its speed_t is the rate itself.
   * A pty takes any rate this way; a serial driver may refuse it (EINVAL),
   * and then takes it through IOSSIOSPEED, which must come after the last
   * tcsetattr, since tcsetattr would set the speed again. */
  cfsetispeed(tio, (speed_t)baud);
  cfsetospeed(tio, (speed_t)baud);
  if (tcsetattr(fd, TCSANOW, tio) == 0) return 0;
  if (errno != EINVAL) return fail_errno(path, "tcsetattr");
  cfsetispeed(tio, B9600);
  cfsetospeed(tio, B9600);
  if (tcsetattr(fd, TCSANOW, tio) != 0) return fail_errno(path, "tcsetattr");
  speed_t rate = (speed_t)baud;
  if (ioctl(fd, IOSSIOSPEED, &rate) != 0) return fail_errno(path, "ioctl(IOSSIOSPEED)");
  return 0;
#else
  return fail(TSD_ERROR_ARGUMENT, 0, "%s: %ld baud is not a rate this system has", path, baud);
#endif
}

/* ---- the port ---- */

tsd_serial *tsd_serial_open(const char *path, long baudrate) {
  if (path == NULL || path[0] == '\0') {
    fail(TSD_ERROR_ARGUMENT, 0, "a serial port needs a path");
    return NULL;
  }
  if (baudrate <= 0) {
    fail(TSD_ERROR_ARGUMENT, 0, "%s: %ld baud: the rate must be positive", path, baudrate);
    return NULL;
  }

  tsd_serial *port = (tsd_serial *)malloc(sizeof(tsd_serial));
  char *copy = (char *)malloc(strlen(path) + 1);
  if (port == NULL || copy == NULL) {
    free(port);
    free(copy);
    fail(TSD_ERROR_MEMORY, ENOMEM, "%s: out of memory", path);
    return NULL;
  }
  strcpy(copy, path);
  port->fd = -1;
  port->baudrate = baudrate;
  port->path = copy;

  /* O_NONBLOCK: open() must not wait for a carrier, and reads never wait. */
  int fd;
  do {
    fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  } while (fd < 0 && errno == EINTR);
  if (fd < 0) {
    fail_errno(path, "open");
    tsd_serial_release(port);
    return NULL;
  }
  port->fd = fd;

  if (!isatty(fd)) {
    fail(TSD_ERROR_ARGUMENT, ENOTTY, "%s: not a serial port (not a tty)", path);
    tsd_serial_release(port);
    return NULL;
  }

  struct termios tio;
  if (tcgetattr(fd, &tio) != 0) {
    fail_errno(path, "tcgetattr");
    tsd_serial_release(port);
    return NULL;
  }
  /* Raw: no byte is dropped, mapped or taken as a signal or for flow control. */
  tio.c_iflag &= ~(tcflag_t)(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY);
  tio.c_oflag &= ~(tcflag_t)OPOST;
  tio.c_lflag &= ~(tcflag_t)(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
  /* 8N1, the receiver on, the modem lines ignored, no hardware flow control. */
  tio.c_cflag &= ~(tcflag_t)(CSIZE | PARENB | CSTOPB);
  tio.c_cflag |= (tcflag_t)(CS8 | CREAD | CLOCAL);
#ifdef CRTSCTS
  tio.c_cflag &= ~(tcflag_t)CRTSCTS;
#endif
  /* VMIN 1 with O_NONBLOCK: a read with nothing waiting fails with EAGAIN,
   * and returns 0 only when the device hung up. With VMIN 0 Linux returns 0
   * for both, and a pulled-out adapter would look like a quiet sensor. */
  tio.c_cc[VMIN] = 1;
  tio.c_cc[VTIME] = 0;

  if (set_line(fd, &tio, baudrate, path) != 0) {
    tsd_serial_release(port);
    return NULL;
  }
  /* What arrived before the line was set may be at the wrong rate. */
  tcflush(fd, TCIFLUSH);
  return port;
}

static long closed_error(const tsd_serial *port) {
  return fail(TSD_ERROR_CLOSED, 0, "%s: the port is closed", port ? port->path : "(no port)");
}

long tsd_serial_read(tsd_serial *port, void *buf, long size) {
  if (port == NULL || port->fd < 0) return closed_error(port);
  if (size < 0) return fail(TSD_ERROR_ARGUMENT, 0, "%s: a read of %ld bytes", port->path, size);
  if (size == 0) return 0;
  ssize_t n;
  do {
    n = read(port->fd, buf, (size_t)size);
  } while (n < 0 && errno == EINTR);
  if (n > 0) return (long)n;
  if (n == 0) return fail(TSD_ERROR_EOF, 0, "%s: the device hung up", port->path);
  if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
  return fail_errno(port->path, "read");
}

/* Milliseconds left until `deadline` (a tsd_clock_now() time), at least 0. */
static int ms_left(double deadline) {
  double left = (deadline - tsd_clock_now()) * 1000.0;
  if (left <= 0.0) return 0;
  return left > 1e9 ? 1000000000 : (int)left + 1;
}

long tsd_serial_write(tsd_serial *port, const char *data, long size) {
  if (port == NULL || port->fd < 0) return closed_error(port);
  if (size < 0) return fail(TSD_ERROR_ARGUMENT, 0, "%s: a write of %ld bytes", port->path, size);
  double deadline = tsd_clock_now() + 1.0;
  long done = 0;
  while (done < size) {
    ssize_t n = write(port->fd, data + done, (size_t)(size - done));
    if (n > 0) {
      done += (long)n;
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) return fail_errno(port->path, "write");
    /* The output is full: wait for room. */
    int left = ms_left(deadline);
    if (left == 0) {
      return fail(TSD_ERROR_IO, ETIMEDOUT, "%s: write: %ld of %ld bytes went out in a second",
                  port->path, done, size);
    }
    struct pollfd p = { port->fd, POLLOUT, 0 };
    if (poll(&p, 1, left) < 0 && errno != EINTR) return fail_errno(port->path, "poll");
  }
  return size;
}

long tsd_serial_wait(tsd_serial *port, long timeout_ms) {
  if (port == NULL || port->fd < 0) return closed_error(port);
  double deadline = timeout_ms > 0 ? tsd_clock_now() + (double)timeout_ms / 1000.0 : 0.0;
  while (1) {
    int wait = timeout_ms < 0 ? -1 : (timeout_ms == 0 ? 0 : ms_left(deadline));
    struct pollfd p = { port->fd, POLLIN, 0 };
    int r = poll(&p, 1, wait);
    /* A hang-up or an error counts as input: the read that follows says what it is. */
    if (r > 0) return 1;
    if (r == 0) return 0;
    if (errno != EINTR) return fail_errno(port->path, "poll");
  }
}

long tsd_serial_close(tsd_serial *port) {
  if (port == NULL || port->fd < 0) return 0;
  int fd = port->fd;
  port->fd = -1;
  if (close(fd) != 0 && errno != EINTR) return fail_errno(port->path, "close");
  return 0;
}

long tsd_serial_closed(const tsd_serial *port) {
  return (port == NULL || port->fd < 0) ? 1 : 0;
}

void tsd_serial_release(tsd_serial *port) {
  if (port == NULL) return;
  if (port->fd >= 0) close(port->fd);
  free(port->path);
  free(port);
}

const char *tsd_serial_path(const tsd_serial *port) {
  return port ? port->path : "";
}

long tsd_serial_baudrate(const tsd_serial *port) {
  return port ? port->baudrate : 0;
}
