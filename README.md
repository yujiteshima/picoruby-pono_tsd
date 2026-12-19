# picoruby-pono_tsd

A [PicoRuby](https://github.com/picoruby/picoruby) driver for the PONO TSD
series of single-point dToF LiDAR modules — TSD10 (10 m / 50 Hz), TSD20
(20 m / 200 Hz), TSD50 (50 m / 500 Hz). All three speak the same UART
protocol; one driver covers the series. The same driver runs on plain
mruby, on a serial device such as a USB adapter (see [Plain
mruby](#plain-mruby)).

The driver is pure Ruby, `mrblib/` only, no `ports/`. The only C is the
serial port that plain mruby lacks (`src/`), which PicoRuby builds leave
out. The sensor free-runs at a
fixed measuring rate and streams one 4-byte frame per measurement, so the
constant-rate sampling that spectral analysis needs is the sensor's job.
What is left for the driver is framing, checksums, resync, and turning
out-of-range readings into something an FFT can sit on — a few dispatches
per frame at 200 Hz, which is comfortably Ruby's side of the line. (The
per-*sample* kilohertz loops live in
[picoruby-dsp](https://github.com/yujiteshima/picoruby-dsp), in C. Same
line, argued from the other side.)

## Usage

```ruby
tsd = TSD.open(unit: :RP2040_UART0, txd_pin: 0, rxd_pin: 1)  # 460800 8N1
tsd.start_ranging
tsd.software_version       #=> "2.3"

tsd.read_distance          #=> 431 (mm)
```

The demo this was built for — a desk fan's rpm, from distance alone:

```ruby
BLADES = 3
RATE   = 200                       # TSD20's native rate

buf = DSP::Buffer.new(256)
mag = DSP::Buffer.new(128)         # reused across windows
fft = DSP::FFT.new(256)
loop do
  held = tsd.fill(buf)             # 256 consecutive samples, 1.28 s
  spec = fft.forward!(buf.hann!)
  f = spec.peak_frequency(sample_rate: RATE.to_f, min_bin: 3, mag: mag)
  puts "#{(f / BLADES * 60).round(1)} rpm" if f
  GC.start
end
```

`min_bin: 3` is not decoration: the series rides on the fan's standoff
distance (a large DC term), and a hann window spreads DC into bins 1 and 2.
Bin 3 upward is signal.

## API

| Method | What it does |
|---|---|
| `TSD.open(unit:, txd_pin:, rxd_pin:, baudrate: 460800, rx_buffer_size: 1024)` | build on a fresh `UART` (PicoRuby) |
| `TSD.open(path:, baudrate: 460800)` | build on a fresh `TSD::Serial`, stamping samples with `TSD.now` (plain mruby) |
| `TSD.new(uart:, clock: nil, frequency: 200)` | bring your own UART (or anything with `#read`/`#write`), and a clock to stamp samples with (anything with `#now`, in seconds) |
| `#read_distance(timeout_ms: 100, raw: false)` | one distance in mm; skips out-of-range unless `raw:` |
| `#fill(buf, timeout_ms: 30_000, times: nil)` | fill any `#size`/`#[]=` object with consecutive samples; returns substituted count. `times:` gets each sample's stamp |
| `#last_time` | the stamp of the sample `read_distance` or `fill` returned last; nil without a clock |
| `#frequency` | the rate the stamps take the sensor to run at: 200 (`frequency:`) until `set_frequency` |
| `#start_ranging` / `#stop_ranging` | returns true on ack |
| `#set_frequency(hz)` / `#frequency=` | 200/100/50/20/10/1 (TSD20; TSD50 is fixed at 500) |
| `#serial_number` / `#software_version` | identity, handy as an is-it-alive check |
| `#drain` | discard buffered frames, e.g. after a pause between windows |
| `#parser` | the `TSD::Parser` underneath, with `out_of_range_count` / `dropped_bytes` |
| `TSD.now` | CLOCK_MONOTONIC in seconds, a Float (plain mruby) |
| `TSD::Serial.new(path, baudrate)` | the serial port: `#read(maxlen = 4096)` (never waits; nil when nothing came), `#write`, `#wait_readable(timeout_ms)`, `#close`, `#closed?`, `#path`, `#baudrate` (plain mruby) |

**Out-of-range readings**: past its range the sensor reports the sentinel
`50000`, not an error. Left in a series it becomes a spike that drowns the
spectrum, so `fill` repeats the last valid reading instead and returns how
often it had to. Leading out-of-range frames (nothing to hold yet) are
dropped, not invented.

## Plain mruby

On plain mruby (3.4.0 and 4.0.0, Linux and macOS) the gem brings its own
serial port, `TSD::Serial`, and `TSD.open(path:)` reads the sensor through
it. One example is a Raspberry Pi with the sensor on a USB serial adapter.

Add the gem to your mruby `build_config.rb` and build:

```ruby
MRuby::Build.new do |conf|
  conf.toolchain
  conf.gembox 'default'
  conf.gem github: 'yujiteshima/picoruby-pono_tsd', branch: 'main'
  # or a local checkout: conf.gem '/path/to/picoruby-pono_tsd'
end
```

```sh
cd <mruby>    # 3.4.0 or 4.0.0
MRUBY_CONFIG=/path/to/build_config.rb rake
```

(`branch: 'main'` is required for the GitHub form; this repository has no
`master` branch.) Then open the device:

```ruby
tsd = TSD.open(path: "/dev/ttyUSB0")    # 460800 8N1, raw: no stty first
tsd.software_version                    #=> "2.3"

buf   = Array.new(256, 0.0)
times = Array.new(256, 0.0)
tsd.fill(buf, times: times)             # times[i]: when buf[i] was read
```

The driver is the same file as on a board; only the link differs. The
keywords given to `TSD.open` pick the link: `unit:`, `txd_pin:` and
`rxd_pin:` for a board's `UART`, or `path:` for a serial device. The build
decides what exists. `mrbgem.rake` compiles `src/` only outside PicoRuby,
and there it also adds `mruby-sleep`: mruby's default gembox has no
`sleep`, and without it the driver's waits would spin. Under PicoRuby
nothing changes: no C is compiled, and `picoruby-uart` is the link as
before.

`TSD::Serial` is a thin binding (`src/serial.c`) over a core in plain C
(`src/core/tsd_serial.c`). The core includes no mruby header and returns
errors as values, so a Spinel binding can call it too. The port is raw
8N1 with no flow control, so every byte of the binary frames arrives as it
was sent. Reads never block. A pulled-out adapter raises
`TSD::Serial::Error`, so it does not look like a quiet sensor. On Linux
the user needs the `dialout` group to open `/dev/ttyUSB*`; the error says
so.

Why not mruby-serialport? The one on mgem-list (last changed in 2018) does
not compile on mruby 4.0.0, which no longer has `mruby/ext/io.h`, and on
3.4.0 it refuses 460800 baud. pbosetti/mruby-serialport (2015, GPL-2.0)
builds on both, but it also stops at 230400 baud, cuts a read at the first
0x00 byte, and drops 0x0D bytes (`IGNCR`). The TSD20 sends binary at
460800 baud, so either gem would need the changes that make up this
binding.

To check a sensor, `example/device_check.rb` reads its version and serial
number, then three seconds of samples, and prints the rate from the
stamps:

```sh
mruby example/device_check.rb /dev/ttyUSB0            # Linux; last line: DEVICE CHECK OK
mruby example/device_check.rb /dev/cu.usbserial-1420  # macOS
```

## Timestamps

With a clock, every sample is stamped with the time it was read.
`TSD.open(path:)` uses `TSD.now`: CLOCK_MONOTONIC in seconds, as a Float.
V4L2 stamps camera frames with the same clock, and `GPU::Camera.now`
(mruby-gpu-camera) reads it, so LiDAR samples and camera frames taken in
one process share a time axis without either gem depending on the other.
Any object with `#now` will do: `TSD.new(uart:, clock:)`.

A read often finds several frames waiting. They left the sensor one period
apart, so the newest gets the time of the read and each earlier one a
period less. The period follows `set_frequency`; until then it is 200 Hz
or what `frequency:` says. Stamps never go back: frames that piled up
behind a late read are spread evenly after the previous newest stamp.

A stamp is when the frame was read. That is later than the measurement by
the frame's time on the wire (87 µs at 460800 baud), the USB adapter's
latency and the driver's polling (up to 1 ms). Most of that is a constant
offset. To line samples up with a camera to the millisecond, estimate the
offset once, for example by cross-correlation, rather than trust it.

## Protocol, as verified against the manual

Data frames are 4 bytes, responses are `len+4`; both checksum the bytes
between header and checksum with `~(sum) & 0xFF`:

```
data:      5C | dist_lo | dist_hi | ck        e.g. 5C 02 11 EC = 4354 mm
response:  5A | cmd|80  | len | payload | ck
command:   5A | cmd     | len | payload | ck
```

The test suite asserts the driver's bytes against every worked example in
the TSD20 user manual — start `5A 0A 02 02 00 F1`, stop `…F3`, 10 Hz
`5A 0B 02 E7 03 08`, the version handshake, the 4354 mm frame. One caveat
for anyone reading the manual: its serial-number example shows a checksum
of `5F` where the (otherwise five-for-five) formula gives `5D`; we take
that for a scan artifact in the PDF.

Frequency setting is `f = 10000 / (divisor + 1)` with the divisor
little-endian in the payload.

## Wiring (TSD20 ↔ Pico 2 W)

3.3 V logic on both sides — no level shifting. ~40 mA average.

| TSD20 pin | Pico 2 W |
|---|---|
| 2 (3.3 V) | 3V3(OUT), pin 36 |
| 6 (GND) | any GND |
| 3 (TX) | GP1 = UART0 RX, pin 2 |
| 4 (RX) | GP0 = UART0 TX, pin 1 |

Pins 1 and 5 stay unconnected. The pigtail ends in tinned strand — solder
header pins on rather than trusting bare strand in a breadboard.

## Two more things to measure

Both give back the same number, g, by different routes — and neither needs
anything but the sensor and something to drop or swing.

| | setup | what is measured | example |
|---|---|---|---|
| pendulum | sensor in the plane of the swing, looking at the bob | the swing frequency; g = 4π²·L·f² | `example/pendulum_g.rb` |
| free fall | sensor looking down at an object, then let go | the curvature of distance against time; g = 2·c₂·rate² | `example/fall_g.rb` |

The pendulum is the fan's opposite: 0.5 Hz where the fan was 57 Hz. The
sensor is set to 50 Hz (`set_frequency(50)`) so that ten seconds fit in 512
samples, and the frequency is read with picoruby-dsp's `goertzel_peak`
rather than an FFT, whose bins are a fifth of the answer wide. The fall has
no frequency at all: `Buffer#polyfit(2)` through the samples between
letting go and landing.

On simulated data with 3 mm of sensor noise (`hosttest/`):

| | g, committed fixture | spread over other seeds |
|---|---|---|
| pendulum, `goertzel_peak` | 9.803 (−0.03 %) | −0.18 … +0.20 % |
| pendulum, FFT + interpolation | 9.709 (−1.00 %) | −0.8 … −1.2 % |
| free fall, 1.2 m, `polyfit` | 9.939 (+1.35 %) | −1.2 … +1.4 % |

Neither example has been run on a board or against a real pendulum yet.
What the simulator cannot say: how much the real sensor's noise and beam
width cost, and how well a small bob or a tumbling object holds the beam.

## The simulator

`sim/tsd_sim.rb` (host CRuby, stdlib only) is the sensor's half of the
wire: something to look at, gaussian noise, and the sensor's two failure
modes — out-of-range frames and stray bytes. Deterministic via its own
LCG, so committed fixtures reproduce anywhere.

`--model` picks the scene:

| model | scene | options |
|---|---|---|
| `fan` (default) | a dip each time a blade crosses the beam | `--rpm --blades --dip-mm --duty` |
| `pendulum` | a bob swinging along the beam, optionally decaying | `--length-mm --amp-mm --tau --g` |
| `fall` | an object let go under the sensor, until the floor | `--start-mm --floor-mm --release --repeat --g` |

```sh
# regenerate the committed test fixture
ruby sim/tsd_sim.rb fixture --rpm 1150 --blades 3 --rate 200 \
    --samples 300 --oor 0.01 --garbage 0.005 --seed 42 \
    --out hosttest/fixture_fan.rb

# raw bytes to stdout
ruby sim/tsd_sim.rb stream --samples 1000 > fan.bin

# real-time pseudo-terminal that answers start/stop/frequency commands
ruby sim/tsd_sim.rb pty --rpm 1150 --blades 3

# a pendulum, or a drop every three seconds, on the same pty
ruby sim/tsd_sim.rb pty --model pendulum --length-mm 1000 --rate 50
ruby sim/tsd_sim.rb pty --model fall --repeat 3
```

## Tests

Two layers. `test/parser_test.rb` is Picotest-shaped — the frame parser and
command builder, every byte vector taken from the manual — and runs under
PicoRuby's own harness:

```sh
cd ../picoruby && rake "test:gems:picoruby[picoruby-pono_tsd]"
```

`hosttest/` holds the full host suites, which need a POSIX build carrying
this gem and picoruby-dsp. `hosttest/picoruby_build_config.rb` is one,
with picoruby-dsp next to this repository:

```sh
cd ../picoruby    # on macOS: LIBRARY_PATH=/opt/homebrew/lib CPATH=/opt/homebrew/include
MRUBY_CONFIG=../picoruby-pono_tsd/hosttest/picoruby_build_config.rb rake
cd ../picoruby-pono_tsd
PICORUBY=../picoruby/build/host-pono_tsd/bin/picoruby hosttest/run.sh
```

`run.sh` runs four suites: the parser check, and three pipeline checks —
fan, pendulum, free fall — each a committed fixture pushed through UART →
driver → `DSP`.

The parser check also runs the driver over a real `UART` object — the POSIX
port backs it with the same ring buffer the ISR feeds on a board, filled
through its `inject_rx` test hook. The pipeline check pushes the committed
fixture through UART → driver → `DSP` and requires the blade-pass peak to
land within one bin of the truth; with the stock fixture that is 1150 rpm
in, 1150.9 rpm out, through 3 out-of-range frames and 5 bytes of line noise.

On plain mruby, `hosttest/run_mruby.sh` runs the parser check, then
`example/device_check.rb` and `hosttest/mruby_check.rb` against the
simulator's pty. `mruby_check.rb` tests `TSD::Serial` on pseudo-terminals
(every byte value both ways, a hang-up, the errors), the stamps on a clock
that moves only when told, the driver over a pty byte for byte, and the
simulator in real time. `hosttest/pty` is a test-only gem that opens the
far end of a pty.

```sh
cd <mruby>        # 3.4.0 or 4.0.0
MRUBY_CONFIG=<this repository>/hosttest/build_config.rb rake
MRUBY=<mruby>/build/host/bin/mruby <this repository>/hosttest/run_mruby.sh
```

The last line is `ALL TESTS PASSED`. CI (`.github/workflows/ci.yml`) runs
this on mruby 3.4.0 and 4.0.0 on Linux (x86-64 and arm64) and macOS. It
also builds PicoRuby with `hosttest/picoruby_build_config.rb` and runs
`hosttest/run.sh` and the picotest suite, and compiles `src/core/` alone
as strict C99.

## Portability

The class body is plain Ruby and the UART is duck-typed, so the same file
runs in three more places than a Pico:

- **plain mruby** — `TSD.open(path:)` on the gem's own serial port (see
  [Plain mruby](#plain-mruby)); the picoruby-uart dependency is declared
  only under PicoRuby. Any `#read`/`#write` object works as well
- **CRuby** — `example/host_cruby.rb` wraps an `IO` in those two methods.
  With the simulator's pty that is a no-hardware test bench; with a TTL-USB
  adapter it reads the real sensor. A Mac and the sensor are enough
- **no sleep_ms** — the driver probes for `sleep_ms`, then `sleep`, at load
  and uses what exists

## License

MIT
