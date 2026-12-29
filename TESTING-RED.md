# Testing the Red 16Line, 4Pre and 8Pre

`fcp-server` has device maps for the **Focusrite Red 16Line**, **Red 4Pre** and **Red 8Pre**, but
nobody has run any of them on the real hardware yet. Everything in them comes from the models'
device descriptors, checked against a Red 8Line, which does work. The driver itself needs nothing
per model: it takes the stream layout, clock sources and the rest from the unit. If you have one of
these units, this guide walks through the checks that would confirm it, and what to send back.

The Red range comes in two pairs that share a design:

| Model | Thunderbolt | Its twin | Differs from the twin by |
|---|---|---|---|
| Red 16Line | 3 | Red 8Pre | — |
| Red 8Pre | 2 | Red 16Line | preamps on inputs 1-8 (not 1-2) |
| Red 4Pre | 2 | Red 8Line (works) | preamps on inputs 1-4 (not 1-2) |

The 16Line and 8Pre are the 8Line with eight more line inputs and outputs. The 8Line's results
suggest most of this will simply work. These are the parts that are unknown or could be wrong:

- **The model ID.** Each unit reports a `MODEL_ID`, which names the model for the driver, for the
  system and for `fcp-server`'s choice of maps. The IDs listed for these three models are expected
  values that no unit has confirmed. If yours reports a different one, it is named "Red" or as the
  wrong model, and gets no maps or the wrong ones. **The ID is the most useful thing you can send**
  (check 1).
- **The meter layout.** Which meter belongs to which router destination is predicted, not
  measured (check 5).
- **What the 8Line does not have:** line inputs and outputs 9-16 (16Line, 8Pre), and preamps
  beyond inputs 1-2 (4Pre, 8Pre).

Some commands below contain a word in angle brackets, such as `<stem>`. Type the value for your
model in its place, without the brackets; each command says what to use. The values for your model:

| Model | Expected model ID | Card ID (`<card ID>`) | Map stem (`<stem>`) |
|---|---|---|---|
| Red 16Line | `0002:0005` | `R16Line` | `red-16line` |
| Red 4Pre | `0002:0003` | `R4Pre` | `red-4pre` |
| Red 8Pre | `0002:0001` | `R8Pre` | `red-8pre` |

## 1. Install

The README covers each step in more detail.

1. **Get the interface onto the PCI bus.**
   - The **16Line** is Thunderbolt 3 and connects directly.
   - The **4Pre** and **8Pre** are Thunderbolt 2. A modern host needs Apple's Thunderbolt 3 to
     Thunderbolt 2 adapter, and on a host whose Thunderbolt 4 is built into the CPU, a dock between
     the host and the adapter. See the README's *Thunderbolt 2 setup*.

   Authorize it if your system asks, then confirm it is there:

   ```sh
   boltctl list
   # If your Red is listed but not authorized, authorize it by its uuid: copy the long
   # "uuid:" value boltctl printed for it, for example
   #   boltctl authorize 8076f600-0000-1200-ffff-ffffffffffff
   lspci -d 1cb5:0002            # must list it
   ```

2. **Build and load the driver** (from this repository):

   ```sh
   make
   sudo make load
   ```

3. **Install `fcp-server` and the device maps** from the `snd_clarett` branch of
   [fcp-support](https://github.com/JustALawnGnome7/fcp-support/tree/snd_clarett):

   ```sh
   git clone -b snd_clarett https://github.com/JustALawnGnome7/fcp-support.git
   cd fcp-support && make && sudo make install
   ```

4. **Build and install alsa-scarlett-gui** from the `snd_clarett` branch of
   [alsa-scarlett-gui](https://github.com/JustALawnGnome7/alsa-scarlett-gui/tree/snd_clarett)
   (its `docs/INSTALL.md` lists the build dependencies):

   ```sh
   git clone -b snd_clarett https://github.com/JustALawnGnome7/alsa-scarlett-gui.git
   cd alsa-scarlett-gui/src && make -j$(nproc) && sudo make install
   ```

5. **Check the model ID.** Find your unit's card number (the number at the start of its line in
   `cat /proc/asound/cards`), then read the ID, which the driver publishes (for card 3):

   ```sh
   alsactl info 3 | grep components
   # components: FCP0002:000x
   ```

   **If it matches the table at the top, there is nothing to do.** If it does not, stop
   `fcp-server` before changing any control, because it may have loaded another model's maps:
   `sudo systemctl stop fcp-server@3`. Then open `/usr/local/share/fcp-server/fcp-models.json` as
   root and give that ID your model's map stem in `"models"`, changing its line if it has one or
   adding it if not. For example, on an 8Pre whose ID is `0002:0009`:

   ```
       "0002:0006": "red-8line",
       "0002:0009": "red-8pre"
   ```

   (mind the comma after the line before it), then start it: `sudo systemctl start
   fcp-server@3`. A later `make install` of `fcp-support` overwrites the file, so make the change
   again if you reinstall.

If a step fails, stop and report it with the error output.

## 2. Checks

Do them in order; each one depends on the one before. For each, note **pass** or **fail**, and
for a failure, what you saw.

### Check 1: the model ID

```sh
sudo dmesg | grep snd_clarett
cat /proc/asound/cards
```

**Expect** a line like this, naming **your** model, here an 8Pre:

```
snd_clarett ...: Red 8Pre: App ..., FPGA ..., Front ...; FCP hwdep, PCM 64/64ch
```

(`PCM 64/60ch` on a 4Pre), and in `/proc/asound/cards` a line with the same name and the card ID
from the table at the top.

If it names another model, or there is an `unlisted model (MODEL_ID {...} ...): named Red` line, the
expected ID is wrong: **send every line exactly as printed.** In that case use the card ID your
system shows in the checks below. If you get a `MODEL_ID unanswered` warning, or an
`outside 1..128` line, send that.

Note your Red's **card number**: the number at the start of its line in `/proc/asound/cards`
(for ` 3 [R8Pre ]: Clarett - Red 8Pre`, it is `3`). In the commands below, type that number where `N`
appears:

```sh
alsactl info N | grep components     # for card 3: alsactl info 3 | grep components
```

**Expect** `FCP` followed by the model ID from the table at the top (`FCP0002:0001` on an 8Pre).
**Send this line even if it matches**: it is what confirms the ID.

### Check 2: the mixer controls

```sh
systemctl status fcp-server@N
journalctl -u fcp-server@N | grep -E "Loaded|rror"
```

**Expect** the service running, with `Loaded FCP ALSA map from .../fcp-alsa-map-<stem>.json` in
its log, where `<stem>` is your model's map stem (`fcp-alsa-map-red-8pre.json` on an 8Pre). In the
two commands above, `N` is the card number again (for card 3: `systemctl status fcp-server@3`).
A `Model ID ...: not in fcp-models.json` warning means your unit's ID is not the expected one: see
step 5 of the install.

Then open **alsa-scarlett-gui**: the main window should show your unit with its controls,
including a preamp section for each of inputs 1-2 (16Line), 1-4 (4Pre) or 1-8 (8Pre).
The Routing window should list every analogue input as a source and every analogue output among
the destinations. The Pre models number their line outputs from 3 (3-10 on the 4Pre, 3-18 on the
8Pre), as on the unit.

If `fcp-server` exits, **send the whole `journalctl -u fcp-server@N` output.**

### Check 3: recording

PipeWire holds the card while it is active, so release it first:

```sh
pactl list cards short
```

This lists every sound card PipeWire knows. Each line's second column is a **card name** such as
`alsa_card.pci-0000_07_00.0`. To find your Red's, run:

```sh
lspci -d 1cb5:0002
```

Its first column is your Red's address, such as `07:00.0`. Your Red's card name is the one in
`pactl list cards short` ending with that address, with the `:` replaced by `_`
(`alsa_card.pci-0000_07_00.0`). Type that name where `<card name>` appears:

```sh
pactl set-card-profile <card name> off
# for example: pactl set-card-profile alsa_card.pci-0000_07_00.0 off
```

Then record, with your card ID from the table at the top in place of `<card ID>`. On a
**Red 4Pre** change `-c 64` to `-c 60` (it records 60 channels):

```sh
arecord -D hw:CARD=<card ID>,0 -c 64 -f S32_LE -r 48000 -d 10 /tmp/red-48k.wav
# on a Red 4Pre:
#   arecord -D hw:CARD=R4Pre,0 -c 60 -f S32_LE -r 48000 -d 10 /tmp/red-48k.wav
```

**Expect** it to run for 10 seconds with no errors. Then check that a signal on an input really
arrives: in the Routing window, see which PCM channel an input you are feeding is routed to,
record again, and look at that channel in any audio editor.

Repeat at **96000** and **192000** Hz: run the same `arecord` command with `-r 48000` changed to
`-r 96000`, then to `-r 192000`. At those rates the interface carries fewer channels, but
the recording keeps its full width; the unused channels should read silence.

Set the profile back afterwards, with the same card name as before:
`pactl set-card-profile <card name> pro-audio`.

### Check 4: playback

In the Routing window, route **PCM 1** and **PCM 2** to **Monitor Output 1** and **2** (there is
no default routing, so playback is silent until you do), then:

All three play 64 channels:

```sh
speaker-test -D hw:CARD=<card ID>,0 -c 64 -F S32_LE -r 48000 -t sine -s 1
```

**Expect** a sine tone from the monitor outputs (`-s 1` plays only channel 1, so the left
side). Release PipeWire first, as in check 3.

### Check 5: meters — the most important check

This is the one prediction that could be wrong without anything else failing.

1. In the Routing window, route a signal to **Monitor Output 1 only**: playback (PCM 1, while
   running the `speaker-test` above), or an input you are feeding.
2. Look at the level meters in the Routing window.

**Expect** the meter on **Monitor Output 1** to move with the signal. On a 16Line or 8Pre, if the
meter on **Headphone 2 (L)** moves instead — four places further along — every output meter is
four places off. That is a known possibility with a one-line fix. **Whatever your model, report
which meter moved**, and if it was somewhere unexpected, where.

Then do the same with a **Line Output** and with **Mixer Input 01** (route a signal into the
mixer).

### Check 6: what the 8Line does not have

**16Line and 8Pre — line inputs and outputs 9-16:**

- Feed a signal into **Line 9** (or any of 9-16), route it to a PCM channel, and confirm it
  records, as in check 3.
- Route a signal to one of the highest line outputs, and confirm its **level**, **mute** and
  **dim** controls in the main window change what comes out of that output.

**4Pre and 8Pre — the extra preamps (inputs 3-4, or 3-8):**

- **Phantom power, Air, high-pass filter and phase** on each: each should show its LED or take
  effect on the unit.
- **Mode**: these inputs offer Mic and Line only (inputs 1-2 also have Inst).
- **Gain**: the fader should change the level in both modes. Note the range you hear, if you
  can — it is only measured on inputs 1-2.
- **Stereo link** on inputs 3-4 (and 5-6, 7-8): linking a pair should make a gain change on one
  input move the other by the same amount, as it does on inputs 1-2.

### Check 7: the rest

Each of these works on the 8Line; just note anything that does not:

- **Preamps** on inputs 1-2: phantom power, Air, high-pass filter, phase, gain, stereo link and
  the Mic/Line/Inst mode.
- **Monitor and headphone knobs** on the front panel: the GUI's faders should follow them.
- **Clock Source** in the main window should list Internal, Wordclock, ADAT 1, ADAT 2, S/PDIF,
  Dante and Loop Sync, and **Sync Status** should read Locked on Internal.
- **Meter Source** should list your model's banks; choosing one should change what the
  front-panel meters show.

## 3. Reporting

Open an issue on this repository with:

- the model as printed on the unit,
- the `snd_clarett` lines from `dmesg` (check 1), and the `components` line, which carries
  the model ID,
- **pass/fail for each check**, with what you saw for any failure, and
- for check 5, **which meter moved**.

Thank you — a few minutes of this turns a model from "expected to work" into supported.
