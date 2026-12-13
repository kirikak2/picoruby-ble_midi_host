MRuby::Gem::Specification.new('picoruby-ble_midi_host') do |spec|
  spec.license = 'MIT'
  spec.author  = 'Toshio Maki'
  spec.summary = 'BLE-MIDI Host (central) transport layer'
  spec.require_name = 'ble_midi_host'
  # The transport registry, the BLE-MIDI codec and the timed ring
  # (midi_transport.h, ble_midi_codec.h, midi_timed_ring.h); the packet
  # helper of the MIDIBASE adapter (midi_packet.h). Not picoruby-midi: it
  # listens there when it is in. The ESP32 port is compiled by the host
  # project (it needs NimBLE and picoruby-ble's ESP32 port), with
  # picoruby-midi_transport's ports/esp32/midi_timed_ring.c.
  spec.add_dependency 'picoruby-midi_transport', github: 'kirikak2/picoruby-midi_transport'
  spec.add_dependency 'picoruby-machine'   # sleep_ms
end
