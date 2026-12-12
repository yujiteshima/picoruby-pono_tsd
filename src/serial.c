/* serial.c -- the binding for mruby over src/core/tsd_serial.c.
 *
 *   TSD.now                         -> Float: CLOCK_MONOTONIC, in seconds
 *   TSD::Serial.new(path, baudrate)    raw 8N1, no flow control
 *   port.read(maxlen = 4096)        -> String of the bytes waiting, or nil when none are
 *   port.write(string)              -> Integer: the bytes written, all of them
 *   port.wait_readable(timeout_ms)  -> true when input is waiting, false on timeout
 *   port.close, port.closed?, port.path, port.baudrate
 *
 * read and write are what TSD needs of a UART, so TSD.new(uart: port) works
 * as on PicoRuby. TSD.now reads the clock that GPU::Camera.now reads.
 *
 * Errors: ArgumentError for an argument the port cannot take; otherwise
 * TSD::Serial::Error (a StandardError): a failed system call, a closed port,
 * a device that hung up. The messages are the core's.
 *
 * Compiled for plain mruby only: on PicoRuby, mrbgem.rake leaves src/ out
 * and the driver reads picoruby-uart's UART.
 */
#include <mruby.h>
#include <mruby/class.h>
#include <mruby/data.h>
#include <mruby/string.h>

#include "tsd_serial.h"

static void serial_free(mrb_state *mrb, void *p) {
  (void)mrb;
  tsd_serial_release((tsd_serial *)p);
}

static const struct mrb_data_type serial_type = { "TSD::Serial", serial_free };

static struct RClass *serial_class(mrb_state *mrb) {
  return mrb_class_get_under(mrb, mrb_class_get(mrb, "TSD"), "Serial");
}

/* Raise what the core recorded: the one place where a kind becomes a class. */
static void raise_last(mrb_state *mrb) {
  const char *message = tsd_last_error_message();
  if (tsd_last_error_kind() == TSD_ERROR_ARGUMENT) {
    mrb_raise(mrb, E_ARGUMENT_ERROR, message);
  }
  mrb_raise(mrb, mrb_class_get_under(mrb, serial_class(mrb), "Error"), message);
}

static tsd_serial *serial_get(mrb_state *mrb, mrb_value self) {
  tsd_serial *port = (tsd_serial *)mrb_data_get_ptr(mrb, self, &serial_type);
  if (port == NULL) mrb_raise(mrb, E_TYPE_ERROR, "uninitialized TSD::Serial");
  return port;
}

/* ---- TSD.now ---- */
static mrb_value tsd_s_now(mrb_state *mrb, mrb_value self) {
  (void)self;
  double now = tsd_clock_now();
  if (now < 0.0) raise_last(mrb);
  return mrb_float_value(mrb, (mrb_float)now);
}

/* ---- TSD::Serial.new(path, baudrate) ---- */
static mrb_value serial_initialize(mrb_state *mrb, mrb_value self) {
  const char *path;
  mrb_int baudrate;
  mrb_get_args(mrb, "zi", &path, &baudrate);

  /* initialize called again on a live port: let go of the old one first. */
  tsd_serial *old = (tsd_serial *)DATA_PTR(self);
  mrb_data_init(self, NULL, &serial_type);
  tsd_serial_release(old);

  tsd_serial *port = tsd_serial_open(path, (long)baudrate);
  if (port == NULL) raise_last(mrb);
  mrb_data_init(self, port, &serial_type);
  return self;
}

/* ---- port.read(maxlen = 4096) ----
 * The bytes waiting, up to maxlen, or nil when none are. Never waits. A
 * driver polls this a thousand times a second, so a read that finds nothing
 * makes no object. */
static mrb_value serial_read(mrb_state *mrb, mrb_value self) {
  mrb_int maxlen = 4096;
  mrb_get_args(mrb, "|i", &maxlen);
  if (maxlen < 0) mrb_raisef(mrb, E_ARGUMENT_ERROR, "negative length %i given", maxlen);
  tsd_serial *port = serial_get(mrb, self);

  char stack[4096];
  if (maxlen <= (mrb_int)sizeof(stack)) {
    long n = tsd_serial_read(port, stack, (long)maxlen);
    if (n < 0) raise_last(mrb);
    if (n == 0) return maxlen == 0 ? mrb_str_new(mrb, NULL, 0) : mrb_nil_value();
    return mrb_str_new(mrb, stack, (mrb_int)n);
  }
  mrb_value buf = mrb_str_new(mrb, NULL, maxlen);
  long n = tsd_serial_read(port, RSTRING_PTR(buf), (long)maxlen);
  if (n < 0) raise_last(mrb);
  if (n == 0) return mrb_nil_value();
  return mrb_str_resize(mrb, buf, (mrb_int)n);
}

/* ---- port.write(string) ---- */
static mrb_value serial_write(mrb_state *mrb, mrb_value self) {
  mrb_value data;
  mrb_get_args(mrb, "S", &data);
  tsd_serial *port = serial_get(mrb, self);
  long n = tsd_serial_write(port, RSTRING_PTR(data), (long)RSTRING_LEN(data));
  if (n < 0) raise_last(mrb);
  return mrb_int_value(mrb, (mrb_int)n);
}

/* ---- port.wait_readable(timeout_ms) ---- */
static mrb_value serial_wait_readable(mrb_state *mrb, mrb_value self) {
  mrb_int timeout_ms;
  mrb_get_args(mrb, "i", &timeout_ms);
  long r = tsd_serial_wait(serial_get(mrb, self), (long)timeout_ms);
  if (r < 0) raise_last(mrb);
  return mrb_bool_value(r > 0);
}

static mrb_value serial_close(mrb_state *mrb, mrb_value self) {
  if (tsd_serial_close(serial_get(mrb, self)) < 0) raise_last(mrb);
  return mrb_nil_value();
}

static mrb_value serial_closed_p(mrb_state *mrb, mrb_value self) {
  return mrb_bool_value(tsd_serial_closed(serial_get(mrb, self)) != 0);
}

static mrb_value serial_path(mrb_state *mrb, mrb_value self) {
  return mrb_str_new_cstr(mrb, tsd_serial_path(serial_get(mrb, self)));
}

static mrb_value serial_baudrate(mrb_state *mrb, mrb_value self) {
  return mrb_int_value(mrb, (mrb_int)tsd_serial_baudrate(serial_get(mrb, self)));
}

void mrb_picoruby_pono_tsd_gem_init(mrb_state *mrb) {
  /* The driver's mrblib reopens these classes after this runs. */
  struct RClass *tsd = mrb_define_class(mrb, "TSD", mrb->object_class);
  mrb_define_class_method(mrb, tsd, "now", tsd_s_now, MRB_ARGS_NONE());

  struct RClass *serial = mrb_define_class_under(mrb, tsd, "Serial", mrb->object_class);
  MRB_SET_INSTANCE_TT(serial, MRB_TT_CDATA);
  mrb_define_class_under(mrb, serial, "Error", mrb->eStandardError_class);

  mrb_define_method(mrb, serial, "initialize",    serial_initialize,    MRB_ARGS_REQ(2));
  mrb_define_method(mrb, serial, "read",          serial_read,          MRB_ARGS_OPT(1));
  mrb_define_method(mrb, serial, "write",         serial_write,         MRB_ARGS_REQ(1));
  mrb_define_method(mrb, serial, "wait_readable", serial_wait_readable, MRB_ARGS_REQ(1));
  mrb_define_method(mrb, serial, "close",         serial_close,         MRB_ARGS_NONE());
  mrb_define_method(mrb, serial, "closed?",       serial_closed_p,      MRB_ARGS_NONE());
  mrb_define_method(mrb, serial, "path",          serial_path,          MRB_ARGS_NONE());
  mrb_define_method(mrb, serial, "baudrate",      serial_baudrate,      MRB_ARGS_NONE());
}

void mrb_picoruby_pono_tsd_gem_final(mrb_state *mrb) {
  (void)mrb;
}
