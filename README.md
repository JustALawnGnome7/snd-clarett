# snd-clarett — Focusrite Clarett/Red (Thunderbolt) ALSA driver

![Stacked smallest to largest: the Clarett 2Pre, 4Pre, 8Pre and 8PreX](docs/claretts.jpg)

Out-of-tree ALSA driver for Focusrite's Thunderbolt audio interfaces — the **Clarett** and
**Red** ranges — as a single module, with the model detected at probe. Supported today: the
**Clarett 2Pre**, **4Pre**, **8Pre** and **8PreX**, and the **Red 8Line**, all at 44.1-192 kHz.
The **Red 16Line**, **4Pre** and **8Pre** have names and device maps, built from their
descriptors and expected model IDs, but have not yet been tested on hardware; if you have one,
[TESTING-RED.md](TESTING-RED.md) lists the checks to run and what to report.

**Status: working.** Mixer control plane (through `fcp-server`), PCM capture and playback
at 44.1–192 kHz, and DIN MIDI, all confirmed on real hardware. Control changes take physical
effect — preamp Mode/Air, monitor Mute/Dim and the SW/HW gain selector all move the hardware —
and settings persist in the device's own NVRAM.

This is a **clean-room reverse-engineered** driver: it was built from black-box observation
of the device's host interface, Focusrite's device descriptors and the public `scarlett2`/FCP
documentation, and no vendor driver code was disassembled or copied. The research behind it —
protocol specification, tools and evidence trail — lives in the
**[clarett-sre](https://github.com/JustALawnGnome7/clarett-sre)** repository.

## The three pieces

The driver is one of three components, following the same split as the mainline 4th-gen
Scarlett driver: the kernel module provides the PCI transport, audio streaming and MIDI, and
the mixer, routing, preamp and metering controls are created in userspace.

| Component | What it does | Source |
|---|---|---|
| **snd-clarett** (this repository) | Kernel driver: FCP hwdep transport, PCM, MIDI | here |
| **fcp-server** | Creates the ALSA mixer controls over the hwdep | [fcp-support, `snd_clarett` branch](https://github.com/JustALawnGnome7/fcp-support/tree/snd_clarett) |
| **alsa-scarlett-gui** | Full mixer, router and level meters | [alsa-scarlett-gui, `snd_clarett` branch](https://github.com/JustALawnGnome7/alsa-scarlett-gui/tree/snd_clarett) |

Use those branches: the Clarett support in `fcp-server` and `alsa-scarlett-gui` is not yet in
Geoffrey Bennett's upstream projects. The `fcp-support` branch also carries the per-model
Clarett and Red **device maps** that `fcp-server` needs, and installs them with the rest of it.
**Update `fcp-server` and its device maps with this driver.** Saving settings to the unit's flash,
the knob follow and the 8PreX's Meter Source tables are `fcp-server`'s, not the driver's. An older
`fcp-server` may not find its maps, and if it runs, its changes are lost at the next power-off, faders
on outputs under the front-panel knob show stale values, and the 8PreX's meter bridge no longer
follows Meter Source. Older Clarett maps also name capture channels in a different order: the driver
now delivers them as the device does, with the loopback pair on channels 11-12 (5-6 on the 2Pre) and
the channels after it two higher than before.

Without the userspace pieces the driver still provides audio and MIDI; only the mixer controls
are missing.

## Requirements

- Kernel headers for your running kernel (this is an out-of-tree module).
- The interface **visible on the host PCI bus** (`lspci -d 1cb5:0002`). The Clarett line is
  Thunderbolt 2, which needs some setup to reach a modern host — see *Thunderbolt 2 setup*
  below.
- Secure Boot **off**, or the module signed with an enrolled key (see *Secure Boot*).
- For the mixer controls: `fcp-server` and `alsa-scarlett-gui`, as above.

## Thunderbolt 2 setup (getting the device onto the PCI bus)

The driver binds a PCI device, so the Clarett must be visible on the host's PCI bus before the
driver can work at all:

```sh
lspci -d 1cb5:0002        # the interface has to show up here first
```

- **Connect it through an Apple Thunderbolt 2 → Thunderbolt 3 adapter.** On a host with
  Thunderbolt 4 built into the CPU (recent Intel laptops), the adapter may not work when
  plugged into the host directly; in this case, put a Thunderbolt dock with its own controller
  between the host and the adapter.
- **Authorize it with `boltctl` first; only lower Thunderbolt security if it never appears.**
  Whether a Thunderbolt 2 unit is listed depends on the host firmware:

  ```sh
  boltctl list                  # is the interface there?
  boltctl authorize <uuid>      # if so, approve it, then re-check lspci
  ```

  Some boards never list these units at all; on those, setting the firmware's Thunderbolt
  security level to none/legacy is the fallback. Also check that `lspci` shows the device after
  authorizing — being authorized is not the same as being on the bus.
- **If `lspci` shows the adapter's bridge but not `1cb5:0002`**, the firmware may not have
  reserved enough PCI bus numbers behind it. Add these kernel boot parameters and reboot:

  ```
  pci=assign-busses,realloc,hpbussize=0x10
  ```

  Try without them first — most hosts do not need them.

## Build & install

```sh
make                        # builds snd-clarett.ko against the running kernel
sudo make load              # loads it (auto-binds PCI 1cb5:0002)
```

Build against another tree with `make KDIR=/path/to/kernel`, and pass module parameters with
`sudo make load ARGS='index=5'`.

To install it permanently instead, so it loads by name:

```sh
sudo make modules_install   # installs under /lib/modules/$(uname -r) and runs depmod
sudo modprobe snd-clarett
```

**Do not use a bare `insmod snd-clarett.ko`.** `insmod` does not resolve dependencies, and this
module needs `snd-pcm`, `snd-hwdep` and `snd-rawmidi` loaded first. On a machine with no other
MIDI device, `snd-rawmidi` is usually absent and `insmod` fails with
`Unknown symbol snd_rawmidi_receive`. `make load` loads the three first; `modprobe` resolves
them itself once the module is installed.

### Keeping it installed across kernel upgrades

`make modules_install` puts the module under the running kernel only, so the next kernel
update leaves you without it. For anything beyond a quick test, install it through a system
that rebuilds it for you.

**DKMS** — works the same on Fedora, Debian/Ubuntu and Arch:

```sh
sudo dnf install dkms        # or: apt install dkms / pacman -S dkms
sudo make dkms-install       # registers the source and builds for the running kernel
sudo modprobe snd-clarett
```

It rebuilds automatically on every kernel install from then on. Check with
`dkms status snd-clarett`, and undo it with `sudo make dkms-uninstall`.

**RPM (Fedora)** — the Fedora-native route is an akmod, which `akmods.service` rebuilds at boot
after a kernel upgrade:

```sh
sudo dnf install akmods rpm-build kernel-devel
make rpm-akmod               # builds the packages and prints the dnf command to install them
```

Read the install transaction before confirming it: `akmods` can pull in a new `kernel-core`
without the matching `kernel-modules`, which boots without graphics or network. Every kernel
package removed at the old version should have a counterpart installed at the new one.

`make rpm-kmod` builds a plain binary module for one kernel instead (`KVER=` to pick it,
default the running one); it does not rebuild itself. `packaging/snd-clarett-dkms.spec` wraps
the DKMS route in an RPM; build instructions are in its header.

Do not install the akmod and DKMS versions together — both land in depmod's search path and
which one loads is undefined (`modinfo -n snd-clarett` names the winner).

Every packaged route loads the module automatically when the interface appears, and installs
the udev naming rules described under *Using it*.

### Secure Boot

With Secure Boot enabled the kernel refuses an unsigned module (`Key was rejected by
service`). Either turn Secure Boot off, or enroll the key the build system signs with:

- **DKMS** signs with its own key; enroll it once with
  `sudo mokutil --import /var/lib/dkms/mok.pub` and confirm at the next reboot.
- **akmod** signs with a key generated on first use; enroll it with
  `sudo mokutil --import /etc/pki/akmods/certs/public_key.der`.

Some laptops ship with Secure Boot set to trust Windows only, in which case Linux's own
bootloader is rejected too; look for a firmware option that enables the Microsoft third-party
UEFI CA.

## Using it

### Controls — mixer, routing, preamps, metering

With `fcp-server` from the fork installed, its udev rule starts an instance for each
interface automatically (`fcp-server@<card>`). To run one by hand instead:

```sh
sudo fcp-server <card-number>
```

Then use **alsa-scarlett-gui** for the full mixer, router and meters, or
`alsamixer -c <card>` for the plain controls.

### Model detection

Every model shares one PCI id, so the model is detected from the device itself: it reports a
model number, and its stream geometry is checked against it. There is nothing to configure, and the driver
logs what it found:

```
snd_clarett 0000:0a:00.0: Clarett 2Pre: App 1016, FPGA 1021; FCP hwdep, PCM 4/14ch, MIDI
```

`App`/`FPGA` (and `Front` on a Red) are the unit's firmware versions. The serial is not logged; it is
in `/sys/bus/pci/devices/<bdf>/serial`.

There is deliberately no way to override detection. The stream is sized from the channel counts
the device reports, not from the model, so a unit the driver does not recognise still records and
plays at its full width: it attaches with its product family's defaults (`Clarett`, `Red` or
`RedNet` as the card name, no model-specific controls) and says in the kernel log that it needs adding.

### PCM (recording and playback)

Capture and playback are standard ALSA PCM devices. **There is no default route** — playback
is silent until you wire a PCM source to a physical output in the router (alsa-scarlett-gui).

### Opening the card directly

The device supports one playback and one capture stream, so while PipeWire holds the card an
application opening it directly gets *"Device or resource busy"*. Either run the application
through PipeWire (`pw-jack <app>`, using its JACK backend), or release the card from PipeWire
while it runs — find the card's name with `pactl list cards short`, then:

```sh
pactl set-card-profile <card name> off         # set it back to pro-audio afterwards
```

### Device names in PipeWire and the desktop

Because every model shares one PCI id, which `pci.ids` names just "Clarett", every unit would
otherwise show up in the desktop as *"Clarett Multichannel"*.
`udev/79-clarett-naming.rules` names each card after the model the unit reports
("Clarett 2Pre", "Red 8Line", …), from the card's `fcp_family` and `fcp_model` attributes, for
everything that reads udev, PipeWire included. The packaged routes install it; otherwise:

```sh
sudo make udev-install           # sudo make udev-uninstall removes it
sudo udevadm control --reload && sudo udevadm trigger -s sound -c change
```

### MIDI

The interface's DIN MIDI ports appear as a standard ALSA rawmidi device. The Red range has no
MIDI ports, so a Red gets no MIDI device.

If you use `amidi` to check MIDI input, pass `-a` and `-c`. Without them it discards Active Sensing
(`FEh`) and Clock (`F8h`) from what it prints, which looks exactly like the interface dropping them.

## Settings persistence

The device **owns its settings**: they live in its own NVRAM and survive power cycles, reboots
and moving to another host. `fcp-server` saves to that NVRAM a couple of seconds after the last
change a client makes, using the save command its device map names; an `fcp-server` whose maps
lack it leaves changes in effect only until the unit is powered off.

Because the device restores its own state, **disable `alsactl` restore for this card**, or it
overwrites that state with an older snapshot on every load. If no other card on the system
relies on it:

```sh
sudo systemctl mask alsa-state alsa-restore
sudo systemctl stop alsa-state alsa-restore
sudo rm /var/lib/alsa/asound.state
```

## Known limitations

- **Above 48 kHz, the router still lists every 48 kHz channel.** At double and quad speed the
  interface drops some ADAT (and, on the Red, Dante) channels; the router goes on showing them,
  though they carry nothing at that rate.
- **Periodic audible glitches on some hosts** come from the host firmware stalling the whole
  machine for tens of milliseconds while a Thunderbolt device streams, not from the driver. The
  kernel log shows them as `stream-svc:` lines with a large `readmax`.
- **Preamp Mode/Air can read wrong right after a cold boot.** The hardware is correct (the
  front-panel LEDs are right); only the on-screen value lags until you touch a control.
- **No per-output mute** — the hardware has none, only the master Mute/Dim.
- **Rarely, no card appears after a Thunderbolt attach.** The driver keeps asking the interface for
  up to 10 seconds and refuses to register if it never answers (it logs *"device did not become
  ready"*). Power-cycle the interface to retry.
- **Some hosts will not start up with a Clarett switched on.** On at least one laptop the
  firmware stops at a black screen, before its logo or the boot menu, while a powered Clarett
  (Thunderbolt 2) is connected, and carries on as soon as the Clarett is switched off. It
  happens before any operating system loads, so the driver plays no part; a Red on the same
  host is unaffected. Switch the Clarett on after the host has started; it attaches normally.

## How it works / contributing

The design, the FCP transport, model detection, diagnostics and the module parameters are
documented in **[DEVELOPMENT.md](DEVELOPMENT.md)**. The protocol specification and the
reverse-engineering record are in
[clarett-sre](https://github.com/JustALawnGnome7/clarett-sre).

## License

**GPL-2.0-only.** The full text is in [LICENSE](LICENSE); every source file carries an
`SPDX-License-Identifier` saying which terms apply to it.

The one exception is `clarett_fcp_uapi.h`, the header describing the hwdep ioctl interface,
which is `GPL-2.0 WITH Linux-syscall-note` — the same terms the kernel puts on its own uapi
headers, so that a userspace program using this interface is not made a derived work by
including it. That exception's text is in
[LICENSES/Linux-syscall-note.txt](LICENSES/Linux-syscall-note.txt).

This driver was produced by clean-room reverse engineering. It is not affiliated with,
endorsed by, or supported by Focusrite, and no vendor driver code was disassembled or
copied in building it.
