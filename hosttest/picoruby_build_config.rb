# POSIX PicoRuby with this gem and picoruby-dsp, for hosttest/run.sh:
#
#   cd <picoruby>
#   MRUBY_CONFIG=<this repository>/hosttest/picoruby_build_config.rb rake
#   PICORUBY=<picoruby>/build/host-pono_tsd/bin/picoruby <this repository>/hosttest/run.sh
#
# picoruby-dsp is taken from next to this repository, or from
# PICORUBY_DSP_DIR. The build has its own name, so that PicoRuby's
# build/host is left alone.
MRuby::Build.new('host-pono_tsd') do |conf|
  conf.toolchain :gcc

  conf.cc.defines << "PICORB_PLATFORM_POSIX"
  conf.cc.defines << "MRB_TICK_UNIT=4"
  conf.cc.defines << "MRB_TIMESLICE_TICK_COUNT=3"
  conf.cc.defines << "MRB_INT64"
  conf.cc.defines << "MRB_NO_BOXING"
  conf.cc.defines << "MRB_UTF8_STRING"

  conf.picoruby

  conf.gembox "mruby-posix"
  conf.gembox "minimum"
  conf.gembox "core"
  conf.gembox "stdlib"
  conf.gem core: "picoruby-bin-picoruby"
  conf.gem core: "picoruby-uart"
  conf.gem gemdir: ENV["PICORUBY_DSP_DIR"] || File.expand_path("../../picoruby-dsp", __dir__)
  conf.gem gemdir: File.expand_path("..", __dir__)
end
