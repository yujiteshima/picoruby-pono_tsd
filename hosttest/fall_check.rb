# End-to-end: simulated free fall -> UART ring buffer -> TSD driver -> DSP -> g.
#
# Expects fixture_fall.rb (SIM_META / SIM_BYTES) prepended, and a build that
# carries picoruby-dsp and picoruby-pono_tsd -- see run.sh.
#
# No frequency here at all: the sensor looks down at an object, the object
# is let go, and the distance grows as g*t^2/2 until the floor. A parabola
# fitted to the samples in between has g in its leading coefficient.

N = 256          # 1.28 s at 200 Hz

$failures = 0

def assert(cond, label)
  if cond
    puts "  PASS #{label}"
  else
    $failures += 1
    puts "  FAIL #{label}"
  end
end

uart = UART.new(unit: :sim0, txd_pin: 0, rxd_pin: 1, baudrate: 460800, rx_buffer_size: 4096)
tsd = TSD.new(uart: uart)
injected = uart.inject_rx(SIM_BYTES)
assert injected == SIM_BYTES.bytesize, "fixture fits the RX ring (#{injected} bytes)"

rate = SIM_META[:rate].to_f
true_g = SIM_META[:g]

buf = DSP::Buffer.new(N)
held = tsd.fill(buf, timeout_ms: 100)
assert !held.nil?, "fill completed (#{N} samples, #{held} held)"

# Where the fall is. The first samples are the object at rest; the largest
# reading is the floor. Keep what lies clear of both by MARGIN, so that
# neither the hand letting go nor the landing is in the fit.
MARGIN = 30.0
rest = buf.polyfit(1, 0, 16)[0]
floor = buf.max
first = 0
first += 1 while first < N && buf[first] < rest + MARGIN
last = first
last += 1 while last < N && buf[last] < floor - MARGIN
count = last - first

# y = c0 + c1*i + c2*i^2 with i in samples, so c2 = g/2 per sample^2, in mm.
c = buf.polyfit(2, first, count)
g = 2.0 * c[2] * rate * rate / 1000.0

puts
puts "  rest #{rest.round(1)} mm, floor #{floor.round(1)} mm"
puts "  fall  samples #{first}...#{last} (#{count}, #{(count / rate).round(3)} s)"
puts "  g     #{g.round(4)} m/s^2, true #{true_g} (#{((g / true_g - 1.0) * 100).round(3)} %)"

assert count > 40, "enough of the fall to fit (#{count} samples)"
assert((g / true_g - 1.0).abs < 0.02, "polyfit: g within 2 % of #{true_g}")

puts
if $failures == 0
  puts "ALL OK"
else
  puts "FAILURES: #{$failures}"
end
