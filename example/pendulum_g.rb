# g from a pendulum, by distance alone.
#
# Hang a bob on a string of known length, put the TSD20 in the plane of the
# swing, level with the bob and looking at it, and let it swing a few
# degrees. The distance then follows the bob back and forth once per period,
# and g = 4*pi^2 * L * f^2.
#
# Wiring as in fan_rpm.rb. Needs picoruby-dsp and picoruby-pono_tsd in the
# build. The measurement below is the one hosttest/pendulum_check.rb runs
# against the simulator; this loop around it has not been run on a board.
#
# Why not the fan's FFT: a 1 m pendulum swings at 0.498 Hz. Ten seconds of
# samples give 0.098 Hz bins, so the FFT's answer is "bin 5, give or take",
# and its interpolated peak came out 1 % low in g on simulated data.
# Buffer#goertzel_peak asks the same samples at candidates 0.02 Hz apart
# and landed within 0.2 %.

LENGTH_M = 1.000     # pivot to the centre of the bob -- measure it
RATE     = 50        # slow signal: let the sensor do the decimating
N        = 512       # 10.24 s

tsd = TSD.open(unit: :RP2040_UART0, txd_pin: 0, rxd_pin: 1)
puts "TSD S#{tsd.serial_number} V#{tsd.software_version}"
puts "could not set #{RATE} Hz -- TSD50 is fixed at 500" unless tsd.set_frequency(RATE)
tsd.start_ranging

buf = DSP::Buffer.new(N)

loop do
  tsd.drain
  held = tsd.fill(buf)
  unless held
    puts "timeout -- is the sensor wired and powered?"
    next
  end
  # Standoff distance out, then the window: the offset is ten times the swing.
  f = buf.remove_mean!.hann!.goertzel_peak(0.2, 2.0, sample_rate: RATE, steps: 90)
  if f
    g = 4.0 * Math::PI * Math::PI * LENGTH_M * f * f
    puts "#{f.round(4)} Hz  period #{(1.0 / f).round(3)} s  g = #{g.round(3)} m/s^2  (held #{held})"
  else
    puts "no peak"
  end
  GC.start
end
