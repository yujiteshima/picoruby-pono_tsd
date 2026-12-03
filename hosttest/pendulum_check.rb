# End-to-end: simulated pendulum -> UART ring buffer -> TSD driver -> DSP -> g.
#
# Expects fixture_pendulum.rb (SIM_META / SIM_BYTES) prepended, and a build
# that carries picoruby-dsp and picoruby-pono_tsd -- see run.sh.
#
# The fan's blade pass sits at 57 Hz, hundreds of bins up. A 1 m pendulum
# swings at 0.4984 Hz, and a 10 s window gives an FFT 0.098 Hz bins: the
# whole answer lives inside five of them. So this is the test of the other
# way to read a frequency -- Buffer#goertzel_peak -- against the FFT on the
# same samples, both scored on the g they imply.

N = 512          # 10.24 s at the sensor's 50 Hz setting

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
length_m = SIM_META[:length_mm] / 1000.0
true_f = 1.0 / SIM_META[:period]
true_g = SIM_META[:g]

buf = DSP::Buffer.new(N)
held = tsd.fill(buf, timeout_ms: 100)
assert !held.nil?, "fill completed (#{N} samples, #{held} held)"

# Off the standoff distance first: 600 mm of offset under an 80 mm swing
# would otherwise own every low candidate.
buf.remove_mean!.hann!

f_goertzel = buf.goertzel_peak(0.2, 2.0, sample_rate: rate, steps: 90)

# forward! consumes the buffer, so the FFT goes second.
f_fft = DSP::FFT.new(N).forward!(buf).peak_frequency(sample_rate: rate, min_bin: 1)

# T = 2*pi*sqrt(L/g)  =>  g = 4*pi^2 * L * f^2
def g_from(f, length_m)
  4.0 * Math::PI * Math::PI * length_m * f * f
end

g_goertzel = g_from(f_goertzel, length_m)
g_fft = g_from(f_fft, length_m)

puts
puts "  swing     true #{true_f.round(5)} Hz (bin #{(rate / N).round(4)} Hz)"
puts "  goertzel  #{f_goertzel.round(5)} Hz -> g = #{g_goertzel.round(4)} (#{((g_goertzel / true_g - 1.0) * 100).round(3)} %)"
puts "  fft       #{f_fft.round(5)} Hz -> g = #{g_fft.round(4)} (#{((g_fft / true_g - 1.0) * 100).round(3)} %)"

assert((g_goertzel / true_g - 1.0).abs < 0.01, "goertzel_peak: g within 1 % of #{true_g}")
assert((g_fft / true_g - 1.0).abs < 0.05, "fft + interpolation: g within 5 %")

puts
if $failures == 0
  puts "ALL OK"
else
  puts "FAILURES: #{$failures}"
end
