MRuby::Gem::Specification.new('picoruby-pono_tsd') do |spec|
  spec.license = 'MIT'
  spec.author  = 'Yuji Teshima'
  spec.version = '0.2.0'
  spec.summary = 'PONO TSD series (TSD10/TSD20/TSD50) single-point ToF LiDAR'

  if build.respond_to?(:picoruby?)
    # PicoRuby: the driver alone, in Ruby, over picoruby-uart's UART, as it
    # always was. picoruby-uart only exists in the PicoRuby tree; a plain mruby
    # build would try to resolve the name against mgem-list and fail.
    spec.add_dependency 'picoruby-uart'
    # src/ is a POSIX serial port for plain mruby, written against mruby's C
    # API. It is not compiled here.
    spec.objs = []
  else
    # Plain mruby: TSD::Serial and TSD.now. src/serial.c is the binding for
    # mruby, over the core in src/core/, plain C that includes no mruby header
    # and that mruby does not compile by itself.
    spec.cc.include_paths << "#{dir}/src/core"
    spec.objs += Dir.glob("#{dir}/src/core/*.c").map do |f|
      objfile(f.relative_path_from(dir).pathmap("#{build_dir}/%X"))
    end
    # The driver waits with Kernel#sleep, which mruby's default gembox leaves
    # out; without it every timeout would spin through its count at once.
    spec.add_dependency 'mruby-sleep', core: 'mruby-sleep'
  end
end
