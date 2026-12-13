# PONO TSD series (TSD10 / TSD20 / TSD50) single-point dToF LiDAR.
#
# The sensor free-runs: once ranging, it emits one 4-byte frame per
# measurement over UART (460800 8N1 from the factory), so the constant-rate
# sampling a spectrum needs is the sensor's job, not this driver's. At the
# series' rates (200 Hz on TSD20, 500 Hz on TSD50) parsing in Ruby costs a
# handful of dispatches per frame -- it is per-sample loops in the kilohertz
# that have to leave Ruby, not this.
#
# Everything here is plain Ruby, and runs where the link to the sensor is:
# PicoRuby's UART on a board, TSD::Serial (src/, C) on plain mruby, or any
# object with #read and #write.
class TSD
  # The sensor reports this instead of a distance when the target is out of
  # range. Left in a series it would dwarf the real signal, so #fill
  # substitutes the last valid reading and counts what it replaced.
  OUT_OF_RANGE = 50000

  # Measuring frequency -> divisor, per the manual: f = 10000 / (divisor + 1).
  # TSD20 accepts these six; TSD50 is fixed at 500 Hz and has no such command.
  FREQUENCY_DIVISORS = {
    200 => 49,
    100 => 99,
    50 => 199,
    20 => 499,
    10 => 999,
    1 => 9999
  }

  # The rate a TSD20 measures at from the factory. Until set_frequency says
  # otherwise, the driver takes the sensor to run at this rate when it puts
  # the samples of one read in time.
  DEFAULT_FREQUENCY = 200

  CMD_BAUDRATE  = 0x06
  CMD_RANGING   = 0x0A
  CMD_FREQUENCY = 0x0B
  CMD_SERIAL    = 0x0D
  CMD_VERSION   = 0x16
  CMD_TO_IIC    = 0x1F

  # PicoRuby provides Kernel#sleep_ms; CRuby has sleep; bare mruby may have
  # neither. Probed once at load so the wait paths work wherever the class
  # does -- with neither, timeout loops still terminate, they just spin.
  HAS_SLEEP_MS = begin
    sleep_ms(0)
    true
  rescue NoMethodError, NameError
    false
  end
  HAS_SLEEP = HAS_SLEEP_MS || begin
    sleep(0)
    true
  rescue NoMethodError, NameError
    false
  end

  # Byte-stream -> frames. Two frame shapes share the stream:
  #   data:     5C | dist_lo | dist_hi | ck            (fixed 4 bytes)
  #   response: 5A | cmd|0x80 | len | payload... | ck  (len+4 bytes)
  # ck = ~(sum of the bytes between header and ck) & 0xFF, both shapes.
  # On any checksum failure one byte is dropped and scanning restarts, so
  # the parser walks back into sync through garbage or a partial frame.
  class Parser
    HEADER_DATA = 0x5C
    HEADER_RESP = 0x5A
    # Longest documented payload is 4 bytes; anything claiming more is noise
    # wearing a header byte, and believing it would stall the scan.
    MAX_PAYLOAD = 16

    # last_time: the time of the distance pop_distance returned last, or nil
    # when it came without one.
    attr_reader :out_of_range_count, :dropped_bytes, :last_time

    def initialize
      @bytes = []
      @distances = []
      @times = []        # one per distance, nil when pushed without a time
      @newest_time = nil
      @last_time = nil
      @responses = []
      @out_of_range_count = 0
      @dropped_bytes = 0
    end

    # Feed bytes as they were read. With a time (in seconds, of any clock:
    # when the read returned), each distance these bytes complete is stamped,
    # in the way #stamp says. period: the sensor's, in seconds.
    def push(data, time = nil, period = 0.0)
      return self unless data
      i = 0
      n = data.bytesize
      while i < n
        @bytes << data.getbyte(i)
        i += 1
      end
      first = @distances.size
      scan
      stamp(@distances.size - first, time, period)
      self
    end

    # Oldest undelivered distance in mm (OUT_OF_RANGE included), or nil.
    # Its time, if it has one, is then #last_time.
    def pop_distance
      @last_time = @times.shift
      @distances.shift
    end

    # Oldest undelivered [cmd, payload_bytes], or nil.
    def pop_response
      @responses.shift
    end

    def pending
      @distances.size
    end

    private

    def scan
      while true
        b = @bytes
        size = b.size
        break if size < 4
        head = b[0]
        if head == HEADER_DATA
          lo = b[1]
          hi = b[2]
          if ((~(lo + hi)) & 0xFF) == b[3]
            d = lo | (hi << 8)
            @out_of_range_count += 1 if d == OUT_OF_RANGE
            @distances << d
            @bytes = b[4, size - 4]
            next
          end
          drop
        elsif head == HEADER_RESP
          len = b[2]
          if len > MAX_PAYLOAD
            drop
            next
          end
          total = len + 4
          break if size < total
          sum = 0
          i = 1
          last = total - 1
          while i < last
            sum += b[i]
            i += 1
          end
          if ((~sum) & 0xFF) == b[last]
            @responses << [b[1], b[3, len]]
            @bytes = b[total, size - total]
            next
          end
          drop
        else
          drop
        end
      end
    end

    def drop
      @bytes.shift
      @dropped_bytes += 1
    end

    # Stamp the `count` distances just parsed, which arrived in one read at
    # `time`. A read that finds several waiting finds frames that left the
    # sensor one period apart, so the newest gets `time` and each earlier one
    # a period less. Stamps never go back: when more frames came than the
    # time since the newest stamp can hold at that pace (a burst after a read
    # that came late), they are spread evenly over that time instead, and a
    # clock that has not moved since (a coarse one) repeats the newest stamp.
    def stamp(count, time, period)
      if time.nil?
        k = 0
        while k < count
          @times << nil
          k += 1
        end
        return
      end
      return if count <= 0
      step = period
      newest = @newest_time
      if newest && time - (count - 1) * step <= newest
        if time > newest
          step = (time - newest) / count
        else
          time = newest
          step = 0.0
        end
      end
      k = 0
      while k < count
        @times << time - (count - 1 - k) * step
        k += 1
      end
      @newest_time = time
    end
  end

  # The clock of TSD.now, for clock:. TSD.now is CLOCK_MONOTONIC in seconds,
  # the clock GPU::Camera stamps frames with, so samples and frames taken in
  # one process line up without either gem knowing the other. It comes with
  # TSD::Serial (src/serial.c on plain mruby); PicoRuby has neither.
  class MonotonicClock
    def now
      TSD.now
    end
  end

  # last_time: when the sample read_distance or fill returned last was read,
  # on the clock's scale (seconds); nil without a clock.
  # frequency: the rate the driver takes the sensor to measure at, in Hz.
  attr_reader :parser, :last_distance, :last_time, :frequency

  # Bring your own UART (anything with #read and #write). TSD.open builds
  # one; this form is what tests use to feed the driver canned bytes.
  #
  # clock: anything with #now, in seconds. With one, every sample is stamped
  # with the time it was read (see Parser#stamp for samples read together);
  # #last_time and fill's times: give the stamps.
  # frequency: what the sensor is already set to, if not DEFAULT_FREQUENCY.
  # Only the stamps use it; set_frequency keeps it up to date.
  def initialize(uart:, clock: nil, frequency: DEFAULT_FREQUENCY)
    @uart = uart
    @clock = clock
    @parser = Parser.new
    @last_distance = nil
    @last_time = nil
    @frequency = frequency
    @period = 1.0 / frequency
  end

  # The link comes from what is passed:
  #   unit:, txd_pin:, rxd_pin:  a board's UART (PicoRuby, picoruby-uart)
  #   path:                      a serial device, such as a USB adapter at
  #                              /dev/ttyUSB0 (plain mruby, TSD::Serial), with
  #                              samples stamped on the clock of TSD.now
  def self.open(unit: nil, txd_pin: nil, rxd_pin: nil, path: nil, baudrate: 460800, rx_buffer_size: 1024)
    if path
      return new(uart: Serial.new(path, baudrate), clock: MonotonicClock.new)
    end
    if unit.nil? || txd_pin.nil? || rxd_pin.nil?
      raise ArgumentError, "TSD.open needs unit:, txd_pin: and rxd_pin: (a board's UART), or path: (a serial device)"
    end
    new(uart: UART.new(
      unit: unit,
      txd_pin: txd_pin,
      rxd_pin: rxd_pin,
      baudrate: baudrate,
      rx_buffer_size: rx_buffer_size
    ))
  end

  # Move whatever the UART has buffered into the parser. Non-blocking. With
  # a clock, the bytes are stamped with the time the read returned.
  def pump
    data = @uart.read
    if data && @clock
      @parser.push(data, @clock.now, @period)
    else
      @parser.push(data)
    end
    self
  end

  # One distance in mm. Out-of-range frames are skipped unless raw: true.
  # nil on timeout. With a clock, #last_time is then when it was read.
  def read_distance(timeout_ms: 100, raw: false)
    t = timeout_ms
    while true
      pump
      while (d = @parser.pop_distance)
        if d == OUT_OF_RANGE
          if raw
            @last_time = @parser.last_time
            return d
          end
        else
          @last_distance = d
          @last_time = @parser.last_time
          return d
        end
      end
      return nil if t <= 0
      wait_ms 1
      t -= 1
    end
  end

  # Fill an indexable (DSP::Buffer, Array -- anything with #size and #[]=)
  # with consecutive samples in mm. Out-of-range frames repeat the last
  # valid distance: the spectrum wants a continuous series, and a 50000
  # spike would drown it. Returns how many samples were substituted, or
  # nil on timeout. 256 samples at 10 Hz take 25.6 s, hence the default.
  #
  # times: a second indexable that gets each sample's time, in seconds on
  # the clock's scale (a substituted sample has its own frame's time).
  # Needs a clock.
  def fill(buf, timeout_ms: 30_000, times: nil)
    if times && @clock.nil?
      raise ArgumentError, "fill(times:) needs a clock: TSD.new(uart:, clock:), or TSD.open(path:)"
    end
    n = buf.size
    i = 0
    held = 0
    t = timeout_ms
    while i < n
      d = @parser.pop_distance
      if d.nil?
        pump
        d = @parser.pop_distance
      end
      if d.nil?
        return nil if t <= 0
        wait_ms 1
        t -= 1
        next
      end
      if d == OUT_OF_RANGE
        held += 1
        # Nothing to hold yet: drop the frame rather than invent a value.
        next if @last_distance.nil?
        d = @last_distance
      else
        @last_distance = d
      end
      buf[i] = d.to_f
      @last_time = @parser.last_time
      times[i] = @last_time if times
      i += 1
    end
    held
  end

  # Discard everything buffered so far, e.g. after a pause between windows.
  def drain
    pump
    while @parser.pop_distance; end
    while @parser.pop_response; end
    self
  end

  def start_ranging(timeout_ms: 200)
    !send_command(CMD_RANGING, [0x02, 0x00], timeout_ms: timeout_ms).nil?
  end

  def stop_ranging(timeout_ms: 200)
    !send_command(CMD_RANGING, [0x00, 0x00], timeout_ms: timeout_ms).nil?
  end

  def set_frequency(hz, timeout_ms: 200)
    div = FREQUENCY_DIVISORS[hz]
    unless div
      raise ArgumentError, "unsupported frequency #{hz} (supported: #{FREQUENCY_DIVISORS.keys.join('/')})"
    end
    ok = !send_command(CMD_FREQUENCY, [div & 0xFF, (div >> 8) & 0xFF], timeout_ms: timeout_ms).nil?
    if ok
      @frequency = hz
      @period = 1.0 / hz
    end
    ok
  end

  def frequency=(hz)
    set_frequency(hz)
  end

  def serial_number(timeout_ms: 200)
    r = send_command(CMD_SERIAL, [CMD_SERIAL, CMD_SERIAL, CMD_SERIAL, CMD_SERIAL], timeout_ms: timeout_ms)
    return nil unless r && r.size >= 4
    r[0] | (r[1] << 8) | (r[2] << 16) | (r[3] << 24)
  end

  def software_version(timeout_ms: 200)
    r = send_command(CMD_VERSION, [CMD_VERSION, CMD_VERSION], timeout_ms: timeout_ms)
    return nil unless r && r.size >= 2
    "#{r[1]}.#{r[0]}"
  end

  # Send one command frame and wait for its response (cmd | 0x80), pumping
  # data frames aside meanwhile -- responses interleave with the ranging
  # stream. Returns the response payload (possibly []), or nil on timeout.
  def send_command(cmd, payload, timeout_ms: 200)
    @uart.write(build_command(cmd, payload))
    want = cmd | 0x80
    t = timeout_ms
    while true
      pump
      while (r = @parser.pop_response)
        return r[1] if r[0] == want
      end
      return nil if t <= 0
      wait_ms 1
      t -= 1
    end
  end

  def build_command(cmd, payload)
    sum = cmd + payload.size
    frame = "\x5A".dup
    frame << cmd.chr
    frame << payload.size.chr
    payload.each do |x|
      x &= 0xFF
      sum += x
      frame << x.chr
    end
    frame << ((~sum) & 0xFF).chr
    frame
  end

  private

  def wait_ms(ms)
    if HAS_SLEEP_MS
      sleep_ms ms
    elsif HAS_SLEEP
      sleep(ms * 0.001)
    end
    ms
  end
end
