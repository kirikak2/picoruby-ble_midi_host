# BLE_MIDI_HOST as a picoruby-midibase transport, like UART::MIDI: each
# connected peripheral (slot) gets getevent / putevent / handle, so it can be
# a MIDIBASE::Router source and sink.
#
# Not in mrblib/: a build without picoruby-midibase (MIDoRI, which uses
# picoruby-midi) has no MIDIBASE to include. A build that has it adds this
# file in its build config (mruby only, as picoruby-midibase is):
#
#   conf.gem github: 'kirikak2/picoruby-ble_midi_host' do |spec|
#     spec.add_dependency 'picoruby-midibase'
#     spec.rbfiles << "#{spec.dir}/mrblib_midibase/ble_midi_host_midibase.rb"
#   end
#
# getevent hands out what arrived at once, not spaced out as picoruby-midi's
# input does (rx_latency does not delay it); its timestamp
# (last_event_timestamp_us, what MIDIBASE::Clock measures the tempo with) is
# when the peripheral sent it, from the BLE-MIDI timestamps. getevent and
# read_available take from the same buffer: use one or the other.
#
#   kb = BLE_MIDI_HOST.connect("WIDI")
#   router = MIDIBASE::Router.new
#   router.connect(:kb, synth)
#   Task.new { loop { router.emit(:kb, kb.getevent) } }
class BLE_MIDI_HOST
  include ::MIDIBASE

  def initialize(slot = 0, time_signature: [4, 4], max_sysex_bytes: ::MIDIBASE::DEFAULT_MAX_SYSEX_BYTES)
    @slot = slot
    initialize_midibase(time_signature: time_signature, max_sysex_bytes: max_sysex_bytes)
  end

  # One message to the peripheral, packed at once (BLE-MIDI frames whole
  # messages) instead of a byte at a time as MIDIBASE#putevent does.
  # @return [Integer, false] bytes sent, or false (not connected / buffer full)
  def putevent(command, *values)
    encoded = ::MIDIBASE.encode(command, *values)
    size = encoded.size
    bytes = "\0" * size
    i = 0
    while i < size
      bytes.setbyte(i, encoded[i])
      i += 1
    end
    BLE_MIDI_HOST._write_message(@slot, bytes) < 0 ? false : size
  end

  private def midi_read_byte
    BLE_MIDI_HOST._read_byte(@slot)
  end

  private def midi_read_timestamp_us
    BLE_MIDI_HOST._read_timestamp_us(@slot) || Machine.uptime_us
  end

  # A lone byte, as a single-byte USB-MIDI packet (CIN 0xF). putevent does
  # not come here.
  private def midi_write_byte(byte)
    BLE_MIDI_HOST._send_packet(@slot, 0, 0x0F, byte, 0, 0)
  end
end
