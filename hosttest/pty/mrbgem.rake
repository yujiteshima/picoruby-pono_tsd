# A test-only gem for hosttest/mruby_check.rb: TSDTest::Pty, the far end of
# a pseudo-terminal, so that TSD::Serial and the driver can be tested on the
# real system calls with no device. List it in the build next to the driver:
#
#   conf.gem '<repository>'
#   conf.gem '<repository>/hosttest/pty'
MRuby::Gem::Specification.new('picoruby-pono_tsd-test-pty') do |spec|
  spec.license = 'MIT'
  spec.author  = 'Yuji Teshima'
  spec.summary = 'A pseudo-terminal for testing picoruby-pono_tsd on plain mruby'
end
