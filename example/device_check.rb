# Check a TSD on a serial port from plain mruby: the version and serial
# number it answers with, then a few seconds of samples and their stamps.
#
#   mruby example/device_check.rb [device] [seconds]
#
#   mruby example/device_check.rb /dev/ttyUSB0             # Linux, a USB adapter
#   mruby example/device_check.rb /dev/cu.usbserial-1420   # macOS
#   mruby example/device_check.rb /dev/ttys004 1           # the simulator's pty
#
# The mruby must carry this gem (README, "Plain mruby"), and the user must be
# allowed to open the device: on Linux, the dialout group, or sudo.
# TSD.open(path:) sets the line itself (460800 baud, raw), so no stty first.
#
# It only reads, except when no samples come: then it sends start ranging,
# the state the sensor powers up in. The last line is "DEVICE CHECK OK" when
# the sensor answered and its samples came at the rate it is set to.

path = ARGV[0] || "/dev/ttyUSB0"
seconds = ARGV[1] ? ARGV[1].to_f : 3.0

def ms(t)
  (t * 1000).round(3)
end

def at(sorted, q)
  sorted[((sorted.size - 1) * q).round]
end

problems = []
tsd = TSD.open(path: path)
version = tsd.software_version(timeout_ms: 500)
serial = tsd.serial_number(timeout_ms: 500)
puts "device    : #{path}"
puts "version   : #{version.inspect}"
puts "serial    : #{serial.inspect}"
if version.nil?
  problems << "no answer to the version command (is the adapter's TX wired to the sensor's RX?)"
end

tsd.drain
if tsd.read_distance(timeout_ms: 300, raw: true).nil?
  started = tsd.start_ranging(timeout_ms: 500)
  puts "ranging   : no samples came; start ranging -> #{started.inspect}"
end
tsd.drain

n = (seconds * tsd.frequency).to_i
n = 16 if n < 16
buf = Array.new(n, 0.0)
times = Array.new(n, 0.0)
out_of_range = tsd.parser.out_of_range_count
t0 = TSD.now
held = tsd.fill(buf, timeout_ms: (seconds * 1000).to_i + 2000, times: times)
wall = TSD.now - t0

if held.nil?
  out_of_range = tsd.parser.out_of_range_count - out_of_range
  if out_of_range > 0
    problems << "fewer than #{n} samples in #{seconds + 2} s, with #{out_of_range} frames out of range " \
                "(is there something within range in front of the sensor?)"
  else
    problems << "fewer than #{n} samples in #{seconds + 2} s"
  end
else
  rate = (n - 1) / (times[n - 1] - times[0])
  gaps = []
  back = 0
  i = 1
  while i < n
    gap = times[i] - times[i - 1]
    back += 1 if gap <= 0
    gaps << gap
    i += 1
  end
  gaps.sort!
  sorted = buf.sort
  puts "samples   : #{n} in #{wall.round(3)} s (#{held} out of range, held at the last distance)"
  puts "rate      : #{rate.round(2)} Hz from the stamps, #{(n / wall).round(2)} Hz from the wall clock " \
       "(set to #{tsd.frequency} Hz)"
  puts "gaps      : min #{ms(gaps[0])} / median #{ms(at(gaps, 0.5))} / 99 % #{ms(at(gaps, 0.99))} / " \
       "max #{ms(gaps[gaps.size - 1])} ms between stamps (period #{ms(1.0 / tsd.frequency)} ms)"
  puts "distance  : min #{sorted[0].round(1)} / median #{at(sorted, 0.5).round(1)} / " \
       "max #{sorted[n - 1].round(1)} mm"
  puts "line      : #{tsd.parser.dropped_bytes} bytes dropped by the parser"
  puts "clock     : the last stamp #{times[n - 1].round(6)} s, TSD.now #{TSD.now.round(6)} s (CLOCK_MONOTONIC)"
  problems << "#{back} stamps did not move forward" if back > 0
  if rate < tsd.frequency * 0.9 || rate > tsd.frequency * 1.1
    problems << "the rate is not within 10 % of #{tsd.frequency} Hz"
  end
end

if problems.empty?
  puts "DEVICE CHECK OK"
else
  puts "DEVICE CHECK FAILED: #{problems.join('; ')}"
end
