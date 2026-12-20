# picoruby-ble_midi_host

BLE-MIDI host (central) transport for PicoRuby: connects to BLE-MIDI
peripherals (keyboards, WIDI / MD-BT01 adapters). Each peripheral is a slot
with a [picoruby-midi](../picoruby-midi) transport of its own, like the
USB-MIDI host's devices on a hub.

```ruby
require 'ble_midi_host'

BLE_MIDI_HOST.scan(timeout_ms: 5000)      # => [{name:, address:, type:, rssi:, known:, connected:}]
kb = BLE_MIDI_HOST.connect("WIDI")        # by name (part of it) or address:; waits for the link
MIDI::Device.new(kb)
BLE_MIDI_HOST.find("WIDI")                # a connected one by name
BLE_MIDI_HOST.devices                     # every connected one
BLE_MIDI_HOST.known / forget(address)     # remembered peripherals (NVS)
BLE_MIDI_HOST.rx_latency = 20             # ms (:auto by default, 0 = off)
```

- Peripherals connected once are remembered (NVS `ble_midi` / `known`) and
  connected again automatically while the host is enabled
  (`BLE_MIDI_HOST.enable = true`, `auto_connect =`). On ESP32; see
  [RP2040 / RP2350](#rp2040--rp2350) for the RAM-only list there.
- Pairing (Just Works, bonded) when the peripheral asks for it.
- Incoming messages keep the spacing of the sender's timestamps
  (`rx_latency`).
- On ESP32, works alongside picoruby-ble's `BLE` class: its scans and
  connects go first; ours (and reconnecting) wait until it is done. Not on
  RP2040 / RP2350.
- Ports: ESP32, on NimBLE through picoruby-ble's shared NimBLE owner, and
  RP2040 / RP2350 with a CYW43439 (Pico W / Pico 2 W) on BTstack. The host
  project compiles the port and defines `BLE_MIDI_HOST_ENABLED=1`; without
  it the port is stubs.
- Build-time knobs (slots, intervals, reconnect timing):
  `include/ble_midi_host_config.h`.

## With picoruby-midibase

Without picoruby-midi, `mrblib_midibase/ble_midi_host_midibase.rb` makes
each connected peripheral (slot) a
[picoruby-midibase](https://github.com/picoruby/picoruby/tree/master/mrbgems/picoruby-midibase)
transport, like `UART::MIDI`: `getevent` / `putevent` / `handle`, so it can
be a `MIDIBASE::Router` source and sink. It is not in `mrblib/` (a build
without picoruby-midibase has no `MIDIBASE` to include); a build that has it
adds the file (mruby only, as picoruby-midibase is):

```ruby
conf.gem github: 'kirikak2/picoruby-ble_midi_host' do |spec|
  spec.add_dependency 'picoruby-midibase'
  spec.rbfiles << "#{spec.dir}/mrblib_midibase/ble_midi_host_midibase.rb"
end
```

```ruby
kb = BLE_MIDI_HOST.connect("WIDI")
router = MIDIBASE::Router.new
router.connect(:kb, synth)                         # e.g. PSG::Synth
Task.new { loop { router.emit(:kb, kb.getevent) } }
kb.putevent(:note_on, 0, 60, 100)                  # to the peripheral
```

- `putevent` packs the whole message into one BLE-MIDI frame (not a byte at
  a time); it returns the bytes sent, or false when not connected or the
  buffer is full.
- `getevent` hands out what has arrived at once: `rx_latency` does not
  delay it. Its timestamp (`last_event_timestamp_us`, what
  `MIDIBASE::Clock` measures the tempo with) is when the peripheral sent it,
  from the BLE-MIDI timestamps.
- `bytes_available` does follow `rx_latency`: a loop that checks it before
  calling `getevent` sees a message only a connection interval and some
  later. Set `BLE_MIDI_HOST.rx_latency = :off` for such a loop.
- `getevent` and `read_available` take from the same buffer: use one or the
  other.

## RP2040 / RP2350

`ports/rp2040/ble_midi_host.c` is the same C API on BTstack, for a Pico W /
Pico 2 W (CYW43439). Connecting is GAP connect, then the MTU (BTstack's GATT
client negotiates it on the first query), the MIDI service, the MIDI I/O
characteristic and the CCCD write, with Just Works pairing first when the
peripheral asks for it. The BTstack host is shared with
picoruby-ble_midi_device: picoruby-midi_transport's
`ports/rp2040/ble_midi_btstack.c` sets it up once and powers the HCI while
either gem uses it.

The build (R2P2's `CMakeLists.txt`, where there is a CYW43):

- defines `BLE_MIDI_RP2_BTSTACK=1` (the shared host) and
  `BLE_MIDI_HOST_ENABLED=1`;
- defines `BLE_MIDI_HOST_MAX_DEVICES` for libmruby too (the build config):
  the Ruby binding sizes its arrays with it;
- adds picoruby-midi_transport's `include/` and `ports/rp2040`, and this
  gem's `include/`, to the include path;
- keeps `BLE_MIDI_HOST_MAX_DEVICES` within BTstack's links
  (`MAX_NR_HCI_CONNECTIONS` in picoruby-ble's `btstack_config.h`), one of
  which is picoruby-ble_midi_device's. R2P2 has 2 links and 1 device.

Limits, against the ESP32 port:

- The CYW43 must be up first: `CYW43.init` in Ruby.
- Not alongside picoruby-ble's `BLE` class, which sets the same BTstack up
  for itself. Use one or the other in a script (why: Midori's
  docs/BLE_MIDI.md §3.3).
- No task of its own. R2P2 runs the CYW43 in poll mode, so BTstack and its
  callbacks run only where the async_context is polled (picoruby-machine's
  scheduler hook and idle); scanning and connecting call BTstack from the
  VM. Sending pushes to the slot's ring and has the next poll write, without
  `BLE_MIDI_HOST_TX_BATCH_US`.
- One peripheral (`BLE_MIDI_HOST_MAX_DEVICES=1`) and 64 packets each way per
  slot (`BLE_MIDI_HOST_RX_PACKETS` / `_TX_PACKETS`; 256 by default) in R2P2's
  build, to fit the RAM.
- Remembered peripherals (`known`) are kept in RAM until reset, and are not
  connected again automatically: `auto_connect` is only stored.
- Checked on a Pico 2 W (RP2350) with R2P2 and picoruby-midibase, sending
  and receiving with an OP-1 field. Not checked yet: a peripheral that asks
  for pairing, and the host and picoruby-ble_midi_device at the same time.
  A Pico W (RP2040) builds the same port, but R2P2's RP2040 build is
  femtoruby only, without picoruby-midibase.

Design and details: Midori's docs/BLE_MIDI.md.
