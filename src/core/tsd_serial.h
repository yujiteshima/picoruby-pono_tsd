/* tsd_serial.h -- a serial port on a POSIX system, and CLOCK_MONOTONIC.
 *
 * The core that plain mruby (src/serial.c) reads the sensor through, and
 * that a Spinel binding can call through ffi_func: no mruby or Spinel header
 * here, only plain types, and errors as values. A function that can fail
 * returns NULL or -1, and the last-error record says why: its kind, its
 * errno when a system call failed, and a message. The record holds from a
 * failed call until the next failed call. One thread, as mruby.
 *
 * The port is raw 8N1 with no flow control: every byte of the sensor's
 * binary frames (0x00, 0x0A, 0x0D, 0x11, 0x13, 0x80 and up) arrives as it
 * was sent. Reads never block; tsd_serial_wait() waits for input.
 */
#ifndef TSD_SERIAL_H
#define TSD_SERIAL_H

/* The kinds of failure. Each binding turns a kind into one exception class. */
#define TSD_OK             0
#define TSD_ERROR_IO       1   /* a system call failed: tsd_last_error_errno() says which errno */
#define TSD_ERROR_ARGUMENT 2   /* an argument the port cannot take, such as an unknown baud rate */
#define TSD_ERROR_CLOSED   3   /* the port is closed */
#define TSD_ERROR_EOF      4   /* the device hung up (a USB adapter was pulled out) */
#define TSD_ERROR_MEMORY   5   /* malloc failed */

typedef struct tsd_serial tsd_serial;

/* The last-error record. */
long        tsd_last_error_kind(void);
long        tsd_last_error_errno(void);
const char *tsd_last_error_message(void);

/* Open `path` (a tty: /dev/ttyUSB0, /dev/cu.usbserial-1420, a pty) at
 * `baudrate`, raw 8N1, no flow control, non-blocking. NULL on failure. */
tsd_serial *tsd_serial_open(const char *path, long baudrate);

/* Copy up to `size` waiting bytes into `buf`. Returns how many, 0 when none
 * are waiting, or -1. Never waits. */
long tsd_serial_read(tsd_serial *port, void *buf, long size);

/* Write all `size` bytes of `data`, waiting while the output is full, for
 * at most a second in all. Returns `size`, or -1. */
long tsd_serial_write(tsd_serial *port, const char *data, long size);

/* Wait until input is waiting, for at most `timeout_ms` (0: just look;
 * negative: no limit). Returns 1 when input is waiting, 0 on timeout, or -1. */
long tsd_serial_wait(tsd_serial *port, long timeout_ms);

/* Close the device. Returns 0, or -1 when close(2) failed (the descriptor is
 * released either way). Closing a closed port does nothing and returns 0. */
long tsd_serial_close(tsd_serial *port);

/* 1 when closed, else 0. */
long tsd_serial_closed(const tsd_serial *port);

/* Close if open, and free the handle. NULL does nothing. */
void tsd_serial_release(tsd_serial *port);

/* What the port was opened with. The path is a copy that the handle owns. */
const char *tsd_serial_path(const tsd_serial *port);
long        tsd_serial_baudrate(const tsd_serial *port);

/* CLOCK_MONOTONIC, in seconds: the clock V4L2 stamps camera frames with, and
 * the one GPU::Camera.now reads, so a sample and a frame stamped in one
 * process can be lined up. -1.0 on failure (the clock is never negative). */
double tsd_clock_now(void);

#endif
