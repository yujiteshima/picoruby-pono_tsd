# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.2.0] - 2026-12-19

First tagged release, adding plain mruby serial support, sample timestamps,
and pendulum / free-fall simulator models.

### Added

- Plain mruby serial port `TSD::Serial` (`#read`, `#write`, `#wait_readable`, `#close`, `#closed?`, `#path`, `#baudrate`, `TSD::Serial::Error`) and `TSD.now` (`CLOCK_MONOTONIC` seconds), bound in `src/serial.c` over the plain-C core in `src/core/tsd_serial.c` / `src/core/tsd_serial.h` (`3374468`).
- `TSD.open(path:, baudrate: 460800)` on plain mruby, opening `TSD::Serial` and stamping samples with `TSD.now` via `TSD::MonotonicClock` (`3374468`).
- Sample timestamps: `clock:` and `frequency:` keywords on `TSD.new`, `times:` on `TSD#fill`, `time` and `period` arguments on `TSD::Parser#push`, `TSD::Parser#last_time`, `TSD#last_time`, and `TSD#frequency`. Frames arriving in one read are spaced one sensor period apart and stamps never go backward (`3374468`).
- `example/device_check.rb` for verifying a real sensor from plain mruby, with diagnostics for missing version responses and out-of-range frames (`3374468`, `1bc1139`).
- Plain mruby host suite (`hosttest/run_mruby.sh`, `hosttest/build_config.rb`, `hosttest/mruby_check.rb`, test-only `hosttest/pty` gem), `hosttest/picoruby_build_config.rb`, and `.github/workflows/ci.yml` covering strict C99 core compilation, mruby 3.4.0 and 4.0.0 on Linux (x86-64/arm64) and macOS, and PicoRuby (`3374468`).
- Pendulum and free-fall models (`--model pendulum`, `--model fall`, `--g`) in `sim/tsd_sim.rb`, matching fixtures and pipeline checks in `hosttest/`, and `example/pendulum_g.rb` / `example/fall_g.rb` (`b1326a2`).
- CRuby host example (`example/host_cruby.rb`) and Picotest suite (`test/parser_test.rb`) split out from `hosttest/` (`741a8de`).

### Changed

- `mrbgem.rake` declares `picoruby-uart` only under PicoRuby (keeping `src/` uncompiled there); outside PicoRuby it compiles `src/` and adds `mruby-sleep` (`741a8de`, `3374468`).
- Driver probes `sleep_ms` then `sleep` at load time, and uses `.dup` on the command frame string literal for CRuby 3.4 compatibility (`741a8de`).
- Simulator answers serial-number and version queries with the manual's example payloads (`741a8de`).

### Fixed

- Simulator pty mode emits frames missed during late sleeps instead of skipping them, stepping only when more than 100 ms behind (`40873a6`).

## [0.1.0] - 2026-08-12

Initial untagged implementation (`da30bdc`).

### Added

- Pure-Ruby driver for PONO TSD10/TSD20/TSD50 (`TSD`, `TSD::Parser`) with framing, checksums, resync through garbage, out-of-range (`50000`) hold-last-valid substitution in `#fill`, and command round-trips (`start_ranging`, `stop_ranging`, `set_frequency`, `frequency=`, `serial_number`, `software_version`).
- Host CRuby simulator `sim/tsd_sim.rb` with the `fan` model (`fixture`, `stream`, `pty` modes).
