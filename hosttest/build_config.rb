# Plain mruby (3.4.0 or 4.0.0) with this gem and the test pty, for
# hosttest/run_mruby.sh:
#
#   cd <mruby>
#   MRUBY_CONFIG=<this repository>/hosttest/build_config.rb rake -j4
#   MRUBY=<mruby>/build/host/bin/mruby <this repository>/hosttest/run_mruby.sh
MRuby::Build.new do |conf|
  conf.toolchain
  conf.gembox 'default'
  conf.gem File.expand_path('..', __dir__)
  conf.gem File.expand_path('pty', __dir__)
end
