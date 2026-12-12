/* pty.c -- TSDTest::Pty, the far end of a pseudo-terminal, for the tests.
 *
 *   pty = TSDTest::Pty.new   a new pty; open pty.path with TSD::Serial
 *   pty.path                 -> String: the device side (/dev/pts/3, /dev/ttys004)
 *   pty.write(string)        -> Integer: how many of its bytes the pty took
 *   pty.read                 -> String of what the device side wrote, or nil
 *   pty.close                   the device side then sees a hang-up
 *
 * Test code, on mruby's API directly. Write to it only after the device side
 * is open: until TSD::Serial makes the line raw, the pty echoes and maps.
 */
#if defined(__APPLE__) && !defined(_DARWIN_C_SOURCE)
#define _DARWIN_C_SOURCE
#endif
#ifndef _XOPEN_SOURCE
#define _XOPEN_SOURCE 600   /* posix_openpt(), grantpt(), unlockpt(), ptsname() */
#endif

#include <mruby.h>
#include <mruby/class.h>
#include <mruby/data.h>
#include <mruby/string.h>

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

typedef struct test_pty {
  int  master;      /* -1 once closed */
  char path[128];
} test_pty;

static void pty_free(mrb_state *mrb, void *p) {
  test_pty *pty = (test_pty *)p;
  if (pty && pty->master >= 0) close(pty->master);
  mrb_free(mrb, p);
}

static const struct mrb_data_type pty_type = { "TSDTest::Pty", pty_free };

static test_pty *pty_get(mrb_state *mrb, mrb_value self) {
  test_pty *pty = (test_pty *)mrb_data_get_ptr(mrb, self, &pty_type);
  if (pty == NULL || pty->master < 0) mrb_raise(mrb, E_RUNTIME_ERROR, "TSDTest::Pty: closed");
  return pty;
}

static mrb_value pty_initialize(mrb_state *mrb, mrb_value self) {
  test_pty *pty = (test_pty *)mrb_calloc(mrb, 1, sizeof(test_pty));
  pty->master = -1;
  mrb_data_init(self, pty, &pty_type);

  int m = posix_openpt(O_RDWR | O_NOCTTY);
  if (m < 0) mrb_raisef(mrb, E_RUNTIME_ERROR, "posix_openpt: %s", strerror(errno));
  pty->master = m;
  if (grantpt(m) != 0 || unlockpt(m) != 0) {
    mrb_raisef(mrb, E_RUNTIME_ERROR, "grantpt/unlockpt: %s", strerror(errno));
  }
  const char *name = ptsname(m);
  if (name == NULL || strlen(name) >= sizeof(pty->path)) {
    mrb_raise(mrb, E_RUNTIME_ERROR, "ptsname failed");
  }
  strcpy(pty->path, name);
  fcntl(m, F_SETFL, fcntl(m, F_GETFL) | O_NONBLOCK);
  return self;
}

static mrb_value pty_path(mrb_state *mrb, mrb_value self) {
  return mrb_str_new_cstr(mrb, pty_get(mrb, self)->path);
}

/* Writes what the pty takes now, and returns how much that was: the device
 * side's input queue is small (1 KiB on macOS), so a long string goes in
 * pieces, read in between. */
static mrb_value pty_write(mrb_state *mrb, mrb_value self) {
  mrb_value data;
  mrb_get_args(mrb, "S", &data);
  test_pty *pty = pty_get(mrb, self);
  ssize_t n;
  do {
    n = write(pty->master, RSTRING_PTR(data), (size_t)RSTRING_LEN(data));
  } while (n < 0 && errno == EINTR);
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) return mrb_int_value(mrb, 0);
    mrb_raisef(mrb, E_RUNTIME_ERROR, "TSDTest::Pty#write: %s", strerror(errno));
  }
  return mrb_int_value(mrb, (mrb_int)n);
}

static mrb_value pty_read(mrb_state *mrb, mrb_value self) {
  test_pty *pty = pty_get(mrb, self);
  char buf[4096];
  ssize_t n;
  do {
    n = read(pty->master, buf, sizeof(buf));
  } while (n < 0 && errno == EINTR);
  if (n > 0) return mrb_str_new(mrb, buf, (mrb_int)n);
  /* Nothing waiting; EIO is Linux's way of saying the device side is closed. */
  if (n == 0 || errno == EAGAIN || errno == EWOULDBLOCK || errno == EIO) return mrb_nil_value();
  mrb_raisef(mrb, E_RUNTIME_ERROR, "TSDTest::Pty#read: %s", strerror(errno));
  return mrb_nil_value();
}

static mrb_value pty_close(mrb_state *mrb, mrb_value self) {
  test_pty *pty = (test_pty *)mrb_data_get_ptr(mrb, self, &pty_type);
  if (pty && pty->master >= 0) {
    close(pty->master);
    pty->master = -1;
  }
  return mrb_nil_value();
}

void mrb_picoruby_pono_tsd_test_pty_gem_init(mrb_state *mrb) {
  struct RClass *mod = mrb_define_module(mrb, "TSDTest");
  struct RClass *pty = mrb_define_class_under(mrb, mod, "Pty", mrb->object_class);
  MRB_SET_INSTANCE_TT(pty, MRB_TT_CDATA);
  mrb_define_method(mrb, pty, "initialize", pty_initialize, MRB_ARGS_NONE());
  mrb_define_method(mrb, pty, "path",       pty_path,       MRB_ARGS_NONE());
  mrb_define_method(mrb, pty, "write",      pty_write,      MRB_ARGS_REQ(1));
  mrb_define_method(mrb, pty, "read",       pty_read,       MRB_ARGS_NONE());
  mrb_define_method(mrb, pty, "close",      pty_close,      MRB_ARGS_NONE());
}

void mrb_picoruby_pono_tsd_test_pty_gem_final(mrb_state *mrb) {
  (void)mrb;
}
