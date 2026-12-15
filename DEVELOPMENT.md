# snd-clarett — internals

Maintainer / contributor documentation. For build and usage, see [README.md](README.md).

This is a clean-room driver, built only from Focusrite's device XML descriptors, black-box MMIO
observation, and the public `scarlett2`/FCP documentation. No vendor driver code was disassembled
or copied. Encodings are per-model; never assume a value carries across models.

## Overview

The driver follows the in-kernel FCP model used by the 4th-gen Scarlett (`sound/usb/fcp.c`): **a
minimal kernel driver that exposes a hwdep interface**, with Geoffrey Bennett's userspace
`fcp-server` implementing the mixer, routing and preamp controls. There is no in-kernel mixer.
What the kernel does own is the part userspace cannot: the PCI transport, the PCM data plane, DIN
MIDI, the sample clock (the `Clock Source` control), and model detection.

| File | Role |
|---|---|
| `clarett_main.c` | PCI probe and removal, the attach sequence, IRQs, the serial sysfs file |
| `clarett_models.c` | The per-model table and model detection |
| `clarett_engine.c` | The data-plane engine (arm/run/stop), the stream's IRQ thread and backstop |
| `clarett_follow.c` | Deferred workers: settings persist, notification relay, front-panel follow |
| `clarett_pm.c` | System sleep (suspend/resume) |
| `clarett_mailbox.c` | FCP command transport over BAR0 |
| `clarett_hwdep.c` | The FCP hwdep ABI consumed by `fcp-server` |
| `clarett_pcm.c` | Capture/playback PCM on the descriptor-ring engine, `Clock Source` |
| `clarett_midi.c` | DIN MIDI rawmidi |
| `clarett_fcp_uapi.h` | The hwdep ioctl ABI (uapi, `Linux-syscall-note`) |

## Transport

The device has one 64 KB MMIO BAR, which carries the whole register interface; audio moves by
bus-master DMA. An FCP command is written into the mailbox at BAR0 `0x8020` (`cmd` with bit 31 as
the execute flag, then `size | seq << 16`, `error`, and the payload at `+0x10` — the scarlett2
header layout), and the doorbell at `0x408` is rung with `1`. The command completes on the phase
bits of cause register `0x400`, delivered on MSI vector 0: bit 0 when the device accepts the
request, bit 1 when its response has landed.

GET responses do not come back through the BAR: the device DMAs them into a host buffer whose
address is programmed at `0x410` (low) / `0x414` (high). The response carries a 16-byte echo of the
FCP header, then the requested bytes.

**The trailing ack (`0x408 = 2`) must wait for that response to land**, not merely for the device to
accept the command. The DMA arrives asynchronously after that, so acknowledging before it lands makes
the device refuse the session (`err=3` on every later command). Bit 1 is that signal, and
`clarett_resp_wait()` then confirms the response header, which is zeroed before each submit so a stale
one cannot satisfy it.

The vec0 ISR is the only reader of `0x400` (read-to-clear): it records the phase bits for the
command in flight and relays the bits above them, the device's events, to fcp-server. While a
command is in flight it reads `0x100` first, because that register's bit 29 reflects "`0x400` has
bits pending". MSI is required: probe fails if the vectors cannot be allocated or hooked.

## The hwdep ABI

`PVERSION`, `CMD`, `INIT`, `SET_METER_MAP`/`SET_METER_LABELS`, and the notification
`read()`/`poll()` relay:

- `CMD` maps straight onto the mailbox — the FCP wire packet *is* the mailbox packet.
- `INIT` runs `INIT_1`/`INIT_2` with the opcodes `fcp-server` passes and returns the firmware-info
  block in `step2[]`. `step0` is zero-filled (its USB `STEP0` class request has no mailbox
  equivalent; `fcp-server` ignores it), and `c->seq` is *not* reset — the driver's own commands
  share it, and the device only echoes seq.
- `SET_METER_MAP`/`SET_METER_LABELS` let `fcp-server` create and drive `Level Meter`: it installs a
  channel → raw-slot map (the control's `.get` polls `GET_METER` and projects through it) plus an
  optional `FCP_CHANNEL_LABELS` TLV. The map's size is fixed once the control exists; a map of a
  different size is rejected until the driver is reloaded.
- **The notification relay delivers the device's event bits.** `0x400` carries the mailbox
  command phase in bits 0-1 and device events above them, and those event bits are the FCP
  notification word: on a Clarett, bit 22 = monitor (the front-panel knob), bit 21 = dim/mute.
  The relay passes them to `fcp-server`, which re-reads the controls whose `notify-client` mask
  matches (`0x600000` in the Clarett maps). An idle Clarett raises none. The Red range uses one bit
  per category of control, from its descriptors: bit 21 preamp gain, bit 22 other input settings,
  bit 23 outputs and knob groups, bit 24 unit-wide settings, bits 25-26 Dante, bit 30 temperature
  (`NOTIFY_EV_RED_*`), and its maps' masks are written against those. A model without
  `clarett_model.notify_word` gets an all-categories wildcard (`~0`) instead. **Driver and maps
  move together:** a map whose masks predate the event bits (the Clarett's `1`, the Red's `1`)
  matches nothing this driver relays, so front-panel changes silently stop reaching the GUI; a new
  map under an older, wildcard-relaying driver still works. Wakes are **rate-limited** to one per 50 ms — deliberately
  a rate limit (one interval after the *first* event of a burst), not a debounce, which against a
  control being moved continuously would never fire.
- **The relay runs while streaming too.** An audio period raises no event bit, so a stream adds no
  relays. Every front-panel control tried on the Clarett and Red units raises an event.
- **The knob follow runs on events:** a relayed monitor or dim/mute event, the card coming up, and
  `fcp-server` committing a SW/HW switch (which the device does not announce).

The device needs no host heartbeat: left with no host traffic for minutes, it still answers and
control writes still take effect. The `Level Meter` control reads the meters on demand, so an idle
card issues no mailbox commands at all.

### Device maps

The device does not self-describe — `DEVMAP_INFO` returns size 0 — so `fcp-server`'s
device-provided map path yields nothing. The maps are authored instead (`fcp-server-data/` in the
clarett-sre project), keyed on the model slug the driver publishes (see below). They currently need
local `fcp-server` patches, listed in that directory's README.

### Things the driver does to the device's config

- **At probe it force-enables hardware Mute/Dim for Monitor Out 1-2** (bytes 72/73, command 3) so the
  global `Mute`/`Dim` act on those outputs — the master flag (offset 24/28) does nothing unless an
  output opts in via its enable bit. The remaining per-output
  mute/dim enables are not exposed. There is no per-output mute on this hardware.
- **It keeps the software gain of a hardware-controlled output in step with the knob.** An output whose volume is set to HW ignores its stored software gain, and the
  device never mirrors the knob back into it — so the GUI fader would not follow, and switching the
  output back to SW would jump to a stale value. On each monitor or dim/mute event the driver writes
  the knob position (byte 112) into the software gain of each HW-controlled output. These writes are
  change-gated and are not persisted to NVRAM.
- **It persists changes, debounced.** Each control commits live (`DATA_CMD{activate}`), and
  `CLARETT_SAVE_DELAY_MS` (2 s) after the last change a single `DATA_CMD{FCP_ACTIVATE_PERSIST}`
  writes the config to NVRAM, coalescing a burst such as a volume drag into one flash write. A
  pending save is flushed at unload.
- A small write-through shadow of the config space (`clarett_set_data()`) exists so the probe-time
  monitor-enable write can read-modify-write correctly. It is seeded at probe with
  `GET_DATA(24, 92)`; nothing reads it for display.

## Probe and model detection

**The driver never arms the device.** A unit that has been set up once — by Focusrite Control, as
every unit in the field has — restores its session from flash at power-up, so config reads,
metering and control writes all work with no host bring-up. Probe leaves the device's routing and
mixer untouched.

Probe sequence:

0. **Minimal register init.** Write `0x510 = 8` and
   `0x500 = 8` (the device-open writes every attach makes), enable the interrupt causes
   (`0x104`), then write the response buffer's address. Nothing else is needed before the first
   command: the register reads, cause-block sweep and inter-group pauses of a normal attach change
   nothing about how the device answers. Credit: Geoffrey D. Bennett established this.
1. **Wait for the response-address acknowledgement.** The device answers the write of the
   response buffer's address (high word, `0x414`) by raising `0x400` bit 0, and does not answer a
   mailbox command sent before that. Probe waits for it, up to 500 ms. The delay
   varies by model: ~0.15 ms on a Red 8Line, ~9.5 ms on a Clarett 2Pre, ~11 ms on a 4Pre, ~13 ms
   on an 8Pre or 8PreX (cold; a warm rebind is faster, ~2 ms on a 2Pre or 4Pre),
   so a fixed pause loses the first command on some model. With the wait, every model answers its
   first command, ~20-40 ms after the PCI enable.
   Credit: Geoffrey D. Bennett identified this handshake.
2. **Ask, and retransmit if unanswered** (fallback). A command sent before the acknowledgement
   completes — DONE is raised — but no response arrives, and the device then refuses anything sent
   as the next sequence number. Asking again as **sequence number 0** is answered, so after an
   unanswered command the mailbox starts the sequence over at 0, and probe re-asks until the device
   answers or 10 s runs out. Each attempt waits 20 ms for its response instead of the mailbox's usual
   100 ms, because a response that lands at all lands within a millisecond.
3. **Detect.** Every model shares PCI id `1cb5:0002` and an identical pre-mailbox surface —
   registers, PCI config space and the BAR0 serial and firmware-info words (placeholders, the same
   on every unit) — but the session names the model. `STREAM_INFO{band 0}` (`0x007001`) answers
   `{u16 playback_channels, u16 capture_channels}`, a pair unique per model bar the Red twins, and is
   the readiness test. `MODEL_ID` (`0x800005`, `{u32 offset, u32 len}` into a 12-byte record) answers
   `{u32 family, u32 model, u32}`: family 1 is the Clarett line, 2 the Red range, and the model word
   differs on every model read. It is the first command the vendor driver sends. A `MODEL_ID` match
   decides the model, and its geometry must agree with the table; a model whose `MODEL_ID` has not
   been read from a unit is matched by geometry instead. Probe then asks `STREAM_INFO` bands 1 and 2
   (double and quad speed) for the capture width S/MUX leaves; see Sample rates below.
4. **Give up.** A unit that has not answered within those 10 s fails the probe with a
   message to power-cycle it. The budget is kept short because a removal of the device (the user
   power-cycling it) waits for its probe to finish.

**Detection is the only path — there is no override — but the stream does not depend on it.**
The `STREAM_INFO{band 0}` answer is kept per card (`playback_ch`/`capture_ch`), and the rings,
descriptors, fragment strides, the engine's arm registers and the PCM are all sized from it, never
from the model table, whose channel counts are only identification keys. The model supplies what the
device does not report: names and slug, config offsets, clock sources, the loopback position, the
notification word. Whether there is a MIDI device is the device's answer too: `MIDI_INFO` (`0x008000`,
the info query of FCP category 8) returns two u16 MIDI port counts, 1 and 1 on every Clarett and 0 on
the Red 8Line, and the rawmidi is created if either is non-zero; the model's `has_midi` is the fallback
if it does not answer, and a cross-check that warns on disagreement. A unit no entry claims (an unknown `MODEL_ID` and geometry, or a `MODEL_ID`
whose entry has a different geometry) **still attaches, on its family's defaults** (Clarett or Red,
from `MODEL_ID`'s family word or register `0x000`): the family's clock sources, notification word and
MIDI or front-panel word, the stream in the device's order, no per-model controls, and a warning with
the raw `MODEL_ID`, geometry and `0x000` values to add a `clarett_model` entry from. Probe fails with
`-ENODEV` only if the device never answers, or reports a width outside 1-128. A unit matched by
geometry logs its `MODEL_ID` at info level, to be added to its entry.

| Model | Playback / capture channels | `MODEL_ID` | Slug |
|---|---|---|---|
| Clarett 2Pre | 4 / 14 | 1, 4 | `clarett-2pre` |
| Clarett 4Pre | 8 / 20 | 1, 3 | `clarett-4pre` |
| Clarett 8Pre | 20 / 20 | 1, 1 | `clarett-8pre` |
| Clarett 8PreX | 28 / 28 | 1, 2 | `clarett-8prex` |
| Red 8Line | 64 / 60 | 2, 6 | `red-8line` |
| Red 16Line (untested) | 64 / 64 | not read | `red-16line` |
| Red 4Pre (untested) | 64 / 60 | not read | `red-4pre` |
| Red 8Pre (untested) | 64 / 64 | not read | `red-8pre` |

The Red models pair up by geometry: the 4Pre reports the 8Line's pair and the 8Pre the 16Line's.
The Red 8Line is identified by its `MODEL_ID`, and a unit answering a `MODEL_ID` the table does not
list is never matched by geometry to a model whose `MODEL_ID` is known, so a Red 4Pre cannot be taken
for the 8Line. Where both twins' `MODEL_ID`s are unknown (the 8Pre and 16Line), or the device does
not answer `MODEL_ID`, the unit's own Thunderbolt controller decides (`tb_gen`, `clarett_unit_tb_gen()`): the
Pre models are Thunderbolt 2 units and the Line models Thunderbolt 3. That controller is always the
endpoint's immediate upstream bridge — through a dock, an adapter or another unit's daisy-chain port,
all of which sit further up the chain — so the test holds on any host. If the bridge is not a known
Intel Thunderbolt controller (a virtual machine, say), the Line model is assumed and a warning says so.
A Red logs which controller identified it:

```
snd_clarett 0000:07:00.0: Red 8Line: identified by its Thunderbolt 3 controller 8086:15d3 (0x000 = 0x042003fc)
```

The slug is published in the card's components string, as `Clarett:<slug>` — the same place
snd-usb-audio puts a USB card's `USB<vid>:<pid>` — readable through the ALSA control API
(`snd_ctl_card_info_get_components()`), with `alsactl info <card>`, and from UCM as
`${CardComponents}`:

```
$ alsactl info 4 | grep components
  components: Clarett:clarett-8prex FCP0001:0002
```

The second component, `FCP<family>:<model>` (hex, four digits each), is the unit's own `MODEL_ID`
answer as it gave it, whichever model entry the driver picked; it is absent if the unit did not
answer. Known values: Clarett 8Pre `0001:0001`, 8PreX `0001:0002`, 4Pre `0001:0003`, 2Pre
`0001:0004`, Red 8Line `0002:0006`.

The same answer is on the sound card as two attributes, one value per file, decimal, present
only when the unit answered:

```
$ cat /sys/class/sound/card4/fcp_family /sys/class/sound/card4/fcp_model
1
2
```

They exist before the card's first uevent, so udev rules can match them; `udev/79-clarett-naming.rules`
uses them to set each model's name (`ID_MODEL_FROM_DATABASE`, which PipeWire takes as the device's
product name, in place of pci.ids' whole-line "Clarett"). Match both: a model number alone may be
shared across families. Install it with `make udev-install` (DKMS installs it too).

The slug is the key `fcp-server` selects its per-model map by. Unlike `card->id` it is never mangled
for uniqueness, so it is a stable contract. The model name is also the card's shortname
(`api.alsa.card.name`); a new model needs its line in `udev/79-clarett-naming.rules` too, or
PipeWire and the desktop show it as pci.ids' "Clarett".

`/proc/asound/card<N>/clarett` carries the model name and the current sample rate, which
`fcp-server` reads to choose the meter layout for the speed:

```
model: Clarett 8PreX
rate: 48000
```

The Thunderbolt DROM names the model as well, but is not used: whether a Thunderbolt 2 unit is
enumerated as a kernel-managed Thunderbolt device at all depends on the host firmware, so it cannot
be relied on.

## PCM data plane

Capture and playback share one descriptor-ring engine (`clarett_pcm.c`). Whichever direction
prepares first arms the engine; the other joins the running clock.

Every interrupt the device raises, period events included, arrives on vector 0, and one function
reads all of its cause registers: `clarett_irq_sweep()` reads the `0x100` summary, then only the
blocks it flags (`0x300` period, `0x200`, `0x400` mailbox phase and events, then the MIDI block:
drain the receive FIFO, refill the transmit FIFO, one acknowledgment for both). MIDI output is
written by the rawmidi trigger until the transmit FIFO is full, then by the transmit-ready interrupt
(`0x500` bit 24, enabled through `0x504` and disabled through `0x508` once nothing is left), so
nothing polls the UART. Reading `0x300` is how a period is acknowledged, so the engine is acked in the interrupt
itself; at a 16-frame period that removed nearly all of the device's period-overrun flags. The sweep
counts the frames the engine advanced (the period counter is modular, so a late read recovers what
it missed) and wakes vector 0's IRQ thread, which drains the RX ring into the capture buffer and
calls `snd_pcm_period_elapsed()`. A per-stream timer, expiring every few periods
(`CLARETT_SVC_BACKSTOP_PERIODS`, at least `CLARETT_SVC_BACKSTOP_MIN_US`), runs the sweep itself when
no period event arrived since its last expiry, as a backstop against a lost interrupt; `backstop=`
in the servicer telemetry counts the events only it found.

The PCM is nonatomic, so `.ack` can sleep: playback is copied into the TX ring on every write the
app makes, only the frames it wrote, ahead of the device's read position with
`CLARETT_TX_GUARD_FRAMES` kept clear. The ring past the app's data is kept silent a full ring ahead,
since the device has no ownership bit and would otherwise replay the previous lap when a client falls
behind or stops. A client holding a lead of a few frames depends on its writes reaching the ring at
once: what it writes into a region already passed is lost as silence.

Before each arm the driver sends `SET_CLOCK{rate, source}` and three sync queries. The vendor's
handshake also reads a port-name string per stream channel (`0x005000`) and declares the stream
widths (`0x007002`/`0x007003`); none of that is needed, since the engine streams at full width
without it, so the driver does not send it. Credit: Geoffrey D. Bennett established this.

- **Descriptor fragments are page-safe.** A fragment is `channels × 4 × 16` bytes; each sits in its
  own power-of-two slot so none straddles a 4 KB page, which the device's per-fragment DMA
  mis-frames. On the 2Pre and 4Pre the fragment is already a power of two; the 8Pre and 8PreX need
  the padding.
- **Buffer size is bounded per stream by the period**: at most `CLARETT_MAX_PERIODS` (4) periods,
  with a floor of `CLARETT_MIN_BUFFER_FRAMES` (128), and always a power of two, so it divides the
  4096-frame hardware ring. `max_buffer` adds an optional hard ceiling.
- **Sample rates** 44.1-192 kHz on every supported model. Which rates are offered comes from the
  device: probe asks `STREAM_INFO` for bands 1 (88.2/96 kHz) and 2 (176.4/192 kHz), and each band
  answered with a valid capture width adds its rates; the first one not answered ends the list.
  The stream width does not change with rate. At double and quad speed the channels S/MUX removes
  still arrive in the stream with junk in them, so the servicer blanks that dead tail of the
  capture frame every period; how many channels stay live is that same `STREAM_INFO` capture word.
  The per-model `rx_live_mid`/`rx_live_high` table is only a cross-check: a disagreement is logged
  at probe, and so is a band the device does not answer for a model the table says runs at it.
  Credit: Geoffrey D. Bennett identified STREAM_INFO and its speed bands.
- **Capture channel order matches the router's PCM names.** The Claretts send the loopback pair
  after the fixed inputs and before ADAT (so S/MUX only ever removes a tail), while the router
  numbers it last (PCM 19-20 on a 4Pre or 8Pre). The capture copy moves the pair to the end of
  each frame, so ALSA capture channel n is the router's PCM n at every rate. Where the pair sits
  comes from the device: `0x007003 {u32 band}` lists every capture channel at that speed (16 bytes
  each: index, port id, port class, type), and the pair is the two channels of class LOOP
  (`0x0c`). The model's measured position is the fallback and a cross-check. The Red range's maps
  name capture channels in stream order, so the Reds keep the device's order
  (`clarett_model.loopback_last`).
- **Clock source** is the `Clock Source` ALSA control, one per card; alsactl's saved state keeps it
  across reloads and re-attaches. Its items come from the device, as the vendor driver's do:
  `0x006000` lists each source's `SET_CLOCK` value and name id, and `0x005000` gives the name (the
  2Pre lists Internal 24, S/PDIF 4, ADAT 0; the other Claretts' S/PDIF is 3). The model's table is
  the fallback if the device does not answer. It is sent with the sample rate in `SET_CLOCK` at every arm, and
  a change to the control is sent at once at the current rate, streaming or not. `Sync Status` (from `fcp-server`)
  shows the lock.
- **There is no default route**: playback is silent until a PCM source is wired to an output in the
  router.
- Surprise removal is handled: the stream servicing and the deferred workers stop before the card
  is disconnected, a dead link (all-ones reads) stops the backstop timer, and the mailbox fails fast
  on a disconnected device.
- **Removal does not wait for userspace.** `clarett_remove()` disconnects the card, tears the hardware
  side down at once (`clarett_hw_teardown()`: settings flush, engine stop, interrupt mask, MSI vectors,
  DMA quiesce) and frees the card with `snd_card_free_when_closed()`, so the rest happens whenever the
  last program closes it. Blocking there deadlocked system resume: a Thunderbolt chain that does not
  survive a sleep is hot-removed while userspace is still frozen, so `fcp-server` and `alsactl` could
  not close their handles until the resume finished. After the teardown `hw_gone` is set and every
  register access, mailbox command, meter read and playback-ring write is refused, because the BAR
  mapping, the response buffer and the stream rings are devres-managed and go when remove returns.
  For the same reason the ALSA PCM buffers are vmalloc rather than device DMA memory (the device never
  DMAs them; the driver copies to and from its own rings): they are freed after the device is gone.

On some hosts low-latency streaming glitches periodically because of a Thunderbolt-triggered
firmware SMI that stalls the whole machine for ~40-60 ms. That is a platform fault, not the driver;
the servicer telemetry below shows it as `readmax`/`gapmax` in the tens of milliseconds.

## System sleep

Suspend to idle, suspend to RAM and hibernation are supported (`clarett_suspend()` /
`clarett_resume()`). The unit has its own power supply and keeps its settings in flash, so only the
host's side of the session is redone:

- **Suspend** marks the card suspended (hwdep and control calls wait), stops the driver's work items,
  flushes a pending settings save, parks MIDI output (clearing its interrupt enable), tears the
  stream engine down and silences the playback ring, then masks the interrupts and drops the device's DMA registration and
  bus mastering, as unload does. ALSA has already suspended any running stream by then.
- **The device goes to D3hot**, left to the PCI core, and keeps its state there (No_Soft_Reset). The
  driver must not save the PCI state itself: the core would then leave the device in D0, and with it
  the parent bridge in the unit's Thunderbolt controller while the chain above powers down, which
  froze a laptop behind a Thunderbolt dock on its way into suspend to idle.
- **Resume** schedules the re-attach to run a second later, once the host is awake, rather than
  touching a device whose Thunderbolt link is still coming back. The card stays suspended until it
  finishes: the attach again (response address, acknowledgement wait) with the mailbox sequence at 0,
  a fresh shadow seed, the monitor Mute/Dim enables, the Clock Source, and a notification that makes
  `fcp-server` re-read every control in case the front panel moved meanwhile. A unit that is gone is
  left for the hotplug removal.
- **Streams are not resumed in place** (no `SNDRV_PCM_INFO_RESUME`): an app re-prepares after resume,
  and the first prepare arms the engine again, as `aplay`, `arecord` and PipeWire all do.
- **MIDI input is muted from suspend until the re-attach has finished.** After a sleep the unit's
  MIDI input FIFO reports old contents of its buffer as new: an 8PreX with its MIDI Out cabled to its
  In, carrying a stream across suspend to idle, got about 220 stale bytes in one burst within 2 ms of
  the wake (far faster than the wire could carry them), after which the stream went on in order. So
  the interrupt handler drains the FIFO without delivering while `midi_rx_discard` is set, and
  `clarett_midi_resume()` drains it once more before delivery and the output drain restart. With
  that, the same stream crosses suspend to idle and suspend to RAM byte-exact. Bytes sent to the
  unit while the host is asleep are lost either way.
- **A chain that does not survive the sleep is removed and found again.** With a Clarett chained
  behind a Red 8Line, the host's Thunderbolt driver reports the link to the Red lost during suspend,
  removes both units while resuming and finds them again about 20 seconds later; the driver probes
  them afresh (this used to freeze the host on resume, see the removal note above). **Known
  limitation:** the unit behind the Red is found again but its PCIe link does not come up until it is
  power-cycled. That happens below the driver, the same with no driver bound.

Tested on every model alone behind a Thunderbolt dock (suspend to idle and to RAM), with a capture
stream running across the sleep on a 2Pre and a Red 8Line, MIDI across a sleep on an 8PreX, and a
Clarett 8PreX chained behind a Red 8Line, both bound with `fcp-server` and `alsactl` holding the cards.

## Kernel log and diagnostics

A healthy load prints **one** line and then stays quiet, including while streaming:

```
snd_clarett 0000:0a:00.0: Clarett 2Pre: App 1016, FPGA 1021; FCP hwdep, PCM 4/14ch, MIDI
```

The versions are the unit's firmware: App, FPGA, and on a Red the front panel (`Front`). They are
appspace words (App at 8, the FPGA build in the low 16 bits of 12, Front at 20), read from the shadow
probe seeds, and match the versions the device descriptors name. The BAR0 words at `0x010`/`0x014` and
`0x8000` look like a serial and firmware ids but read the same placeholders on every unit, so the
driver ignores them. **The unit's serial** is the first line of the flash `App_Env` segment
(`SERIAL_NO = <digits>`). It is exposed as `/sys/bus/pci/devices/<bdf>/serial`, as the USB core
exposes a USB device's, and never logged: a kernel log is what gets pasted into public bug reports.
It is read with `FLASH_INFO`/`FLASH_SEGMENT_INFO`/`FLASH_READ` on the file's **first read**, not at
probe, then cached (one attempt; `-ENODATA` if it failed). A flash read can be slow: on a Red 8Line a
64-byte read at attach once outlasted the normal 100 ms response deadline, and the lost response left
the session answering every later command with no data, so fcp-server started on garbage. Flash
commands (`0x004xxx`) therefore get a 2 s response deadline (`CLARETT_FLASH_TIMEOUT_MS`), and nothing
reads flash on the attach path.

- **info** — the probe summary above, and a `stream-svc:` line for any 2-second window (or any
  stream) in which something went wrong: a late servicer tick, a device-side period overrun, a
  playback underrun, a capture fault, an unusable `0x300` sample, or a period event only the
  backstop found. Also a one-off `stream-cause:` line per stream if the `0x100` summary ever shows
  a bit whose meaning is not established. Silence during playback is the healthy state.
- **warn** — degraded but working: a short MSI vector count, a subsystem that failed to register, a
  config-shadow seed failure, a transiently unreachable link, and a stream whose engine raised no
  period at all (`stream engine raised no period`: armed, but moving no audio). The driver then
  resets the device once the stream has closed (`device reset`), at most once every 30 s; if a
  stream after that raises none either, or the reset fails, a power cycle of the unit clears it.
  The usual cause is caught one stream earlier: about one stop in a thousand at 96 or 192 kHz leaves
  the capture block hung on its last descriptor (`0x110` bit 0, which reads 1 while the engine runs,
  stays set; no register write releases it), and the next arm would raise no period. The driver
  checks `0x110` after every stop and resets the device straight away when it has not gone idle
  (`stream engine did not go idle after the stop`), so the next stream starts on a clean engine.
- **err** — the device never became ready (no card was registered), or MSI could not be set up
  (probe fails: vector 0 completes every mailbox command).
- **debug** — everything else: register dumps at probe and arm, descriptor-ring geometry, the
  stream handshake, the per-command mailbox trace, and the healthy-case servicer telemetry.

To bring the detail back at runtime, with no reload:

```sh
# everything (includes the per-command mailbox trace — very noisy)
echo 'module snd_clarett +p' | sudo tee /sys/kernel/debug/dynamic_debug/control

# just the servicer telemetry: match the one statement by its format string
echo 'format "stream-svc:" +p' | sudo tee /sys/kernel/debug/dynamic_debug/control

# or scope it by file / function
echo 'file clarett_engine.c +p' | sudo tee /sys/kernel/debug/dynamic_debug/control
echo 'func clarett_stream_service +p' | sudo tee /sys/kernel/debug/dynamic_debug/control
```

`-p` in place of `+p` turns them off again. To catch probe-time lines, pass it at load instead:
`sudo make load ARGS="dyndbg='+p'"`.

Reading the servicer line: `gapmax` is the longest interval between ticks and tracks the nominal
period, so divide by it before calling anything a stall. Judge a stream by `late`, `overrun` and
`badreads`, which are zero when healthy. `readmax` is the slowest single register read.
`underrun` and `rxfault` count `0x100` reads showing bit 4 (the playback engine ran dry) and bit 5
(the capture engine failed); neither can occur with the engine at the vendor's setting, so both are
zero. `cause` is every bit the `0x100` summary showed during the run, OR'd together: `0x80000000`
(a period event pending) is normal, `0x20000000` means a mailbox command overlapped a tick, `0xf` is
the stream-stop class, `0x10` and `0x20` are bits 4 and 5, and anything else is a bit nobody has
characterised — the servicer says so at `info` the first time it sees one (`stream-cause:`).
`cat /proc/asound/card<N>/pcm*/sub*/status` shows which process owns a running stream
(`owner_pid`) — the card allows one playback and one capture stream, so a second client gets
*busy*.

## Module parameters

`modinfo snd-clarett` lists them:

- `index`, `id`, `enable` — the standard ALSA per-card arrays: pin a card's number, set its ID
  string, or leave a unit unregistered (`enable=0`). A card takes the lowest entry no other live
  Clarett/Red card holds, so a unit power-cycled on its own keeps its entry. With several units,
  entries follow attach order, and a unit refused by `enable` does not keep its entry.
- `max_buffer` — optional hard ceiling on the ALSA buffer, in frames (`0`, the default, leaves it to
  the per-period rule).

Per-command mailbox telemetry is a dynamic-debug message: enable it with
`echo 'format "FCPr" +p' > /sys/kernel/debug/dynamic_debug/control`.

## Settings persistence

The device owns its settings: they live in its NVRAM and survive power cycles, reboots and moving
to another host, so the driver does not re-apply them. This mirrors the in-kernel scarlett2 policy.

- **`alsactl` restore must be disabled for this card** (see README.md), or it overwrites the
  device's stored state on every load with an older snapshot.
- **Preamp Mode/Air can read wrong right after a cold boot.** The preamp bytes (Mode `166+i`, Air
  `174+i`) read back correctly within a powered session and across a module reload. But at power-up
  the device restores Mode/Air to the hardware from NVRAM while bringing the host-readable config up
  at a fixed default that does not mirror it, so the display can disagree with the front-panel LEDs
  until a control is touched. The hardware is correct; there is no read of the true preamp state on a
  fresh boot. A `GET_DATA` of that range from userspace, through the hwdep, shows what the device
  reports.
