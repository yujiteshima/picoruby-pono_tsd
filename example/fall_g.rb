# g from a falling object, by distance alone.
#
# Mount the TSD20 looking straight down. Hold something flat and matte --
# a paperback -- a hand's width under it, and let go. The distance grows as
# g*t^2/2 until the floor; a parabola through those samples has g/2 as its
# leading coefficient.
#
# Wiring as in fan_rpm.rb. Needs picoruby-dsp and picoruby-pono_tsd in the
# build. The measurement below is the one hosttest/fall_check.rb runs
# against the simulator; this loop around it has not been run on a board.
#
# Expect a percent or so of scatter from one drop: a metre of fall is 0.45 s,
# ninety samples at 200 Hz, and simulated drops with 3 mm of noise spread
# +-1.3 %. Air drag on a light object pulls the real number down further.

RATE   = 200
N      = 256         # 1.28 s: release to floor for anything up to 2 m
MARGIN = 30.0        # mm kept clear of the hand and of the floor
TRIGGER = 50         # mm of movement that counts as "let go"

tsd = TSD.open(unit: :RP2040_UART0, txd_pin: 0, rxd_pin: 1)
puts "TSD S#{tsd.serial_number} V#{tsd.software_version}"
tsd.start_ranging

buf = DSP::Buffer.new(N)

loop do
  puts "hold the object under the sensor..."
  tsd.drain
  rest = tsd.read_distance(timeout_ms: 1000)
  next unless rest

  # Wait for it to move. The fit does not need the moment of release --
  # c0 and c1 absorb where and how fast it was at the first sample -- so
  # starting a little late costs samples, not accuracy.
  while (d = tsd.read_distance(timeout_ms: 1000)) && d < rest + TRIGGER
  end
  next unless d

  held = tsd.fill(buf, timeout_ms: 3000)
  next unless held

  floor = buf.max
  first = 0
  last = 0
  last += 1 while last < N && buf[last] < floor - MARGIN
  count = last - first
  if count < 20
    puts "only #{count} samples of fall -- drop from higher"
    next
  end

  c = buf.polyfit(2, first, count)
  g = 2.0 * c[2] * RATE * RATE / 1000.0
  puts "fell #{(floor - rest).round} mm in #{count} samples: g = #{g.round(3)} m/s^2"
  GC.start
end
