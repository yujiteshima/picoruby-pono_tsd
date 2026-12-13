# Plain mruby: TSD.now and TSD::Serial (src/), and the driver over them.
#
# Runs on pseudo-terminals, so no device is needed: TSDTest::Pty
# (hosttest/pty) is the sensor's end of the wire. Expects the committed fan
# fixture (SIM_META / SIM_BYTES) pasted in front of it, and takes the path
# of the simulator's pty (`ruby sim/tsd_sim.rb pty`) as an argument for the
# real-time part. hosttest/run_mruby.sh does both:
#
#   MRUBY=<mruby>/build/host/bin/mruby hosttest/run_mruby.sh
#
# The last line is "ALL TESTS PASSED" when every test passed.

$tests = 0
$failures = 0

def check(ok, label, detail = nil)
  $tests += 1
  if ok
    puts "  PASS #{label}"
  else
    $failures += 1
    puts "  FAIL #{label}#{detail ? ": #{detail}" : ''}"
  end
end

def assert(cond, label)
  check(cond, label)
end

def assert_equal(expected, actual, label)
  check(expected == actual, label, "expected #{expected.inspect}, got #{actual.inspect}")
end

def assert_raise(klass, label, pattern = nil)
  yield
  check(false, label, "nothing raised")
rescue => e
  ok = e.is_a?(klass) && (pattern.nil? || e.message.include?(pattern))
  check(ok, label, "#{e.class}: #{e.message}")
end

# Read from `port` until `count` bytes came, or a second went by.
def read_bytes(port, count)
  got = ""
  deadline = TSD.now + 1.0
  while got.bytesize < count && TSD.now < deadline
    port.wait_readable(10)
    s = port.read
    got << s if s
  end
  got
end

# What the device side wrote, gathered from the pty for a moment.
def pty_read_all(pty)
  got = ""
  deadline = TSD.now + 0.2
  while TSD.now < deadline
    s = pty.read
    if s
      got << s
    elsif !got.empty?
      break
    else
      sleep 0.005
    end
  end
  got
end

# Bytes to the device side in pieces, each pumped into the driver before the
# next: a pty holds 1 KiB on macOS. Then everything waiting is pumped.
def feed(pty, tsd, bytes)
  off = 0
  while off < bytes.bytesize
    off += pty.write(bytes.byteslice(off, 256))
    tsd.pump
  end
  sleep 0.02
  10.times { tsd.pump }
end

def frame(mm)
  lo = mm & 0xFF
  hi = (mm >> 8) & 0xFF
  "\x5C".dup << lo.chr << hi.chr << ((~(lo + hi)) & 0xFF).chr
end

# A clock for the stamping tests, that only moves when told to.
class StepClock
  attr_accessor :time

  def initialize(time)
    @time = time
  end

  def now
    @time
  end
end

# A UART that hands out one queued chunk per read.
class ChunkUart
  def initialize
    @chunks = []
  end

  def <<(chunk)
    @chunks << chunk
    self
  end

  def read
    @chunks.shift
  end

  def write(data)
    data.bytesize
  end
end

def close_to(a, b)
  !a.nil? && !b.nil? && (a - b).abs < 1e-9
end

puts "== TSD.now: CLOCK_MONOTONIC, in seconds =="

t0 = TSD.now
sleep 0.05
t1 = TSD.now
assert t0.is_a?(Float), "TSD.now is a Float (#{t0})"
assert t1 - t0 >= 0.045 && t1 - t0 < 1.0, "it moves with time: #{((t1 - t0) * 1000).round(2)} ms over sleep 0.05"
back = 0
prev = TSD.now
1000.times do
  t = TSD.now
  back += 1 if t < prev
  prev = t
end
assert_equal 0, back, "it never goes back over 1000 reads"
clock = TSD::MonotonicClock.new
a = TSD.now
b = clock.now
assert b >= a && b - a < 0.1, "TSD::MonotonicClock#now reads the same clock"

puts "== TSD::Serial on a pty =="

pty = TSDTest::Pty.new
port = TSD::Serial.new(pty.path, 460800)
assert_equal pty.path, port.path, "path"
assert_equal 460800, port.baudrate, "baudrate"
assert_equal false, port.closed?, "open"
assert_equal nil, port.read, "read with nothing waiting is nil"
assert_equal false, port.wait_readable(0), "wait_readable(0) with nothing waiting"

all = ""
256.times { |i| all << i.chr }
assert_equal 256, pty.write(all), "the pty takes all 256 byte values"
got = read_bytes(port, 256)
assert_equal all, got, "every byte value arrives as sent (no CR/NL mapping, no XON/XOFF, no stripping)"

assert_equal 256, port.write(all), "write returns the bytes written"
assert_equal all, pty_read_all(pty), "and every byte value leaves as given"

pty.write("abcdef")
port.wait_readable(1000)
sleep 0.01
assert_equal "abc", port.read(3), "read(3) takes three"
assert_equal "def", port.read, "the rest stays for the next read"
assert_equal "", port.read(0), "read(0) is an empty String"
assert_raise(ArgumentError, "read(-1) raises ArgumentError") { port.read(-1) }

big = "x" * 1000
assert_equal 1000, pty.write(big), "1000 bytes into the pty"
assert_equal big, read_bytes(port, 1000), "read with the default maxlen gathers them"

start = TSD.now
r = port.wait_readable(50)
waited = TSD.now - start
assert_equal false, r, "wait_readable(50) with nothing coming is false"
assert waited >= 0.045 && waited < 0.5, "and it waited about 50 ms (#{(waited * 1000).round(1)} ms)"
pty.write("z")
assert_equal true, port.wait_readable(1000), "wait_readable wakes on input"
port.read

port.close
assert_equal true, port.closed?, "closed? after close"
port.close
assert true, "close twice does nothing"
assert_raise(TSD::Serial::Error, "read on a closed port raises", "closed") { port.read }
assert_raise(TSD::Serial::Error, "write on a closed port raises", "closed") { port.write("x") }
pty.close

pty = TSDTest::Pty.new
port = TSD::Serial.new(pty.path, 460800)
pty.close
assert_raise(TSD::Serial::Error, "read after the far end hung up raises") do
  port.wait_readable(100)
  port.read
end
port.close

assert_raise(TSD::Serial::Error, "a path that is not there raises TSD::Serial::Error", "No such file") do
  TSD::Serial.new("/nonexistent/ttyUSB9", 460800)
end
assert_raise(ArgumentError, "a device that is not a tty raises ArgumentError", "not a tty") do
  TSD::Serial.new("/dev/null", 460800)
end
pty = TSDTest::Pty.new
assert_raise(ArgumentError, "a rate of 0 raises ArgumentError", "positive") { TSD::Serial.new(pty.path, 0) }
assert TSD::Serial::Error.new.is_a?(StandardError), "TSD::Serial::Error is a StandardError"
pty.close

puts "== stamps (a clock that moves only when told) =="

clock = StepClock.new(100.0)
uart = ChunkUart.new
tsd = TSD.new(uart: uart, clock: clock)
assert_equal 200, tsd.frequency, "frequency starts at DEFAULT_FREQUENCY"
assert_equal nil, tsd.last_time, "no last_time before a sample"

uart << frame(301)
tsd.pump
assert_equal 301, tsd.read_distance(timeout_ms: 0), "one frame"
assert close_to(100.0, tsd.last_time), "a frame read alone is stamped with the time of its read"

clock.time = 100.050
uart << frame(302) + frame(303) + frame(304)
tsd.pump
d = []
t = []
3.times do
  d << tsd.read_distance(timeout_ms: 0)
  t << tsd.last_time
end
assert_equal [302, 303, 304], d, "three frames in one read"
assert close_to(100.040, t[0]) && close_to(100.045, t[1]) && close_to(100.050, t[2]),
       "they are stamped back from the read, one period (5 ms) apart: #{t.inspect}"

clock.time = 100.052
uart << frame(305) + frame(306) + frame(307) + frame(308)
tsd.pump
t = []
4.times do
  tsd.read_distance(timeout_ms: 0)
  t << tsd.last_time
end
assert close_to(100.0505, t[0]) && close_to(100.051, t[1]) && close_to(100.0515, t[2]) && close_to(100.052, t[3]),
       "a burst after a late read is spread after the newest stamp: #{t.inspect}"

uart << frame(390) + frame(391)
tsd.pump
tsd.read_distance(timeout_ms: 0)
t0 = tsd.last_time
tsd.read_distance(timeout_ms: 0)
assert close_to(100.052, t0) && close_to(100.052, tsd.last_time),
       "a clock that has not moved repeats the newest stamp, never goes back: #{[t0, tsd.last_time].inspect}"

clock.time = 101.0
uart << frame(309)[0, 2]
tsd.pump
clock.time = 101.004
uart << frame(309)[2, 2]
tsd.pump
assert_equal 309, tsd.read_distance(timeout_ms: 0), "a frame split over two reads"
assert close_to(101.004, tsd.last_time), "is stamped by the read that completed it"

clock.time = 102.0
uart << frame(310) + frame(TSD::OUT_OF_RANGE) + frame(311)
tsd.pump
assert_equal 310, tsd.read_distance(timeout_ms: 0), "valid frame"
assert_equal 311, tsd.read_distance(timeout_ms: 0), "out-of-range skipped"
assert close_to(102.0, tsd.last_time), "the time is that of the frame returned, not of the one skipped"

clock.time = 103.0
uart << frame(TSD::OUT_OF_RANGE) + frame(312) + frame(TSD::OUT_OF_RANGE) + frame(313)
tsd.pump
buf = [0.0, 0.0, 0.0, 0.0]
times = [0.0, 0.0, 0.0, 0.0]
held = tsd.fill(buf, timeout_ms: 0, times: times)
assert_equal 2, held, "fill substitutes out-of-range frames"
assert_equal [311.0, 312.0, 312.0, 313.0], buf, "and holds the last valid distance"
assert close_to(102.985, times[0]) && close_to(102.990, times[1]) &&
       close_to(102.995, times[2]) && close_to(103.0, times[3]),
       "times: every sample has its own frame's time, a held one too: #{times.inspect}"
assert close_to(103.0, tsd.last_time), "last_time follows fill"

uart << "\x5A\x8B\x02\x63\x00\x0F"
assert tsd.set_frequency(100), "set_frequency(100) acknowledged"
assert_equal 100, tsd.frequency, "frequency follows set_frequency"
clock.time = 104.0
uart << frame(314) + frame(315)
tsd.pump
tsd.read_distance(timeout_ms: 0)
t0 = tsd.last_time
tsd.read_distance(timeout_ms: 0)
assert close_to(103.990, t0) && close_to(104.0, tsd.last_time), "and the period with it (10 ms)"
assert_equal false, tsd.set_frequency(50, timeout_ms: 5), "set_frequency without an answer is false"
assert_equal 100, tsd.frequency, "and leaves frequency as it was"

slow = TSD.new(uart: ChunkUart.new, clock: StepClock.new(0.0), frequency: 50)
assert_equal 50, slow.frequency, "frequency: tells the driver the sensor's rate"

plain = TSD.new(uart: ChunkUart.new << frame(320) + frame(321))
assert_equal 320, plain.read_distance(timeout_ms: 0), "without a clock"
assert_equal nil, plain.last_time, "samples have no time"
assert_raise(ArgumentError, "fill(times:) without a clock raises", "clock") do
  plain.fill([0.0], timeout_ms: 0, times: [0.0])
end

parser = TSD::Parser.new
parser.push(frame(330) + frame(331), 7.0, 0.005)
parser.pop_distance
assert close_to(6.995, parser.last_time), "Parser#push(data, time, period) stamps too"
parser.push(frame(332))
parser.pop_distance
parser.pop_distance
assert_equal nil, parser.last_time, "and Parser#push(data) leaves a frame without one"

assert_raise(ArgumentError, "TSD.open without a link raises", "path:") { TSD.open(baudrate: 460800) }

puts "== the driver over a pty: TSD.open(path:) =="

pty = TSDTest::Pty.new
tsd = TSD.open(path: pty.path)
pty.write("\x5A\x96\x02\x03\x02\x62")
assert_equal "2.3", tsd.software_version, "software_version over the pty"
assert_equal "\x5A\x16\x02\x16\x16\xBB", pty_read_all(pty), "the version command, byte for byte as in the manual"
pty.write("\x5A\x8A\x02\x02\x00\x71")
assert_equal true, tsd.start_ranging, "start_ranging acknowledged"
assert_equal "\x5A\x0A\x02\x02\x00\xF1", pty_read_all(pty), "the start command, as in the manual"
pty.write("\x5A\x8B\x02\xC7\x00\xAB")
assert_equal true, tsd.set_frequency(50), "set_frequency(50) acknowledged"
assert_equal "\x5A\x0B\x02\xC7\x00\x2B", pty_read_all(pty), "the 50 Hz command"
assert_equal 50, tsd.frequency, "frequency is 50"
pty.write("\x5A\x8B\x02\x31\x00\x41")
assert_equal true, tsd.set_frequency(200), "and back to 200"
pty_read_all(pty)

before = TSD.now
pty.write(frame(4354) + frame(TSD::OUT_OF_RANGE) + frame(512))
assert_equal 4354, tsd.read_distance(timeout_ms: 1000), "a distance over the pty"
first = tsd.last_time
assert_equal 512, tsd.read_distance(timeout_ms: 1000), "the next valid one"
after = TSD.now
assert first > before - 0.02 && tsd.last_time <= after, "stamped on TSD.now's clock"
assert close_to(first + 0.010, tsd.last_time), "frames read together are a period apart (#{((tsd.last_time - first) * 1000).round(3)} ms over two periods)"

tsd.drain
feed(pty, tsd, SIM_BYTES)
n = 256
buf = Array.new(n, 0.0)
times = Array.new(n, 0.0)
held = tsd.fill(buf, timeout_ms: 100, times: times)
assert_equal SIM_META[:oor_frames], held, "the fan fixture: out-of-range frames substituted (#{held})"
assert_equal SIM_META[:garbage_bytes], tsd.parser.dropped_bytes, "garbage bytes dropped (#{tsd.parser.dropped_bytes})"
lo = buf.min
hi = buf.max
assert lo > 200.0 && hi < 400.0, "distances in the fan's range (#{lo.round(1)} .. #{hi.round(1)} mm)"
increasing = true
(1...n).each { |i| increasing = false if times[i] <= times[i - 1] }
assert increasing, "the 256 times increase"
pty.close

sim = ARGV[0]
if sim
  puts "== the simulator, in real time: #{sim} =="

  tsd = TSD.open(path: sim)
  assert_equal "2.3", tsd.software_version(timeout_ms: 500), "software_version"
  assert_equal 272, tsd.serial_number(timeout_ms: 500), "serial_number"
  assert tsd.start_ranging(timeout_ms: 500), "start_ranging"
  tsd.drain

  n = 200
  buf = Array.new(n, 0.0)
  times = Array.new(n, 0.0)
  t0 = TSD.now
  held = tsd.fill(buf, timeout_ms: 5000, times: times)
  wall = TSD.now - t0
  assert !held.nil?, "fill: #{n} samples in #{wall.round(3)} s"
  span = times[n - 1] - times[0]
  rate = (n - 1) / span
  gaps = []
  (1...n).each { |i| gaps << times[i] - times[i - 1] }
  gaps.sort!
  median = gaps[n / 2] * 1000
  assert rate > 180 && rate < 220, "rate from the stamps: #{rate.round(1)} Hz (the simulator sends 200)"
  assert gaps[0] > 0, "the stamps increase (smallest gap #{(gaps[0] * 1000).round(3)} ms, " \
                      "median #{median.round(3)} ms, largest #{(gaps[gaps.size - 1] * 1000).round(3)} ms)"
  assert times[n - 1] <= TSD.now && times[0] >= t0 - 1.0, "on TSD.now's clock"
  lo = buf.min
  hi = buf.max
  assert lo > 150.0 && hi < 450.0, "distances in the fan's range (#{lo.round(1)} .. #{hi.round(1)} mm)"

  assert tsd.set_frequency(50, timeout_ms: 500), "set_frequency(50)"
  tsd.drain
  n = 25
  buf = Array.new(n, 0.0)
  times = Array.new(n, 0.0)
  tsd.fill(buf, timeout_ms: 5000, times: times)
  rate = (n - 1) / (times[n - 1] - times[0])
  assert rate > 40 && rate < 60, "at 50 Hz: #{rate.round(1)} Hz from the stamps"
  assert tsd.set_frequency(200, timeout_ms: 500), "set_frequency(200)"
  assert tsd.stop_ranging(timeout_ms: 500), "stop_ranging"
else
  puts "SKIP the simulator: no pty path given (see hosttest/run_mruby.sh)"
end

puts
puts "#{$tests} tests, #{$tests - $failures} passed, #{$failures} failed"
puts($failures == 0 ? "ALL TESTS PASSED" : "TESTS FAILED")
