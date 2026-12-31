# RPM packaging for snd-clarett, the Fedora/RPM-Fusion way: kmodtool expands into a
# kmod-snd-clarett-<kernel> subpackage per kernel built for, plus an akmod-snd-clarett
# that ships the source RPM and lets the akmods service rebuild it locally whenever a
# new kernel is installed.
#
# The spec has to be installed in %%{_specdir} before building, not built in place: the
# akmod is produced by kmodtool's %%akmod_install re-invoking `rpmbuild -bs` against
# %%{_specdir}/%%{name}.spec, and it fails there if the file is somewhere else.
#
# The Makefile does all of that, and is the recipe to use:
#
#   make -C .. rpm-akmod            # the akmod — rebuilds itself for each new kernel
#   make -C .. rpm-kmod             # a binary kmod for the running kernel
#   make -C .. rpm-kmod KVER=<ver>  # ... or for another one
#
# It builds the tarball, stages both it and this spec into %%{_topdir}, and prints the
# resulting packages rather than installing them. By hand it is:
#
#   make -C .. dist
#   cp ../snd-clarett-*.tar.gz ~/rpmbuild/SOURCES/
#   cp snd-clarett-kmod.spec   ~/rpmbuild/SPECS/
#   rpmbuild -bb --define 'buildforkernels akmod' ~/rpmbuild/SPECS/snd-clarett-kmod.spec
#   rpmbuild -bb --define "kernels $(uname -r)"   ~/rpmbuild/SPECS/snd-clarett-kmod.spec
#
# Note there is deliberately no plain `rpmbuild -bb` recipe here. Without either define,
# kmodtool takes its "build for the current kernels" path, which requires --repo and the
# buildsys-build-<repo>-kerneldevpkgs helper — RPM Fusion build-farm infrastructure that
# is not present on an ordinary Fedora machine. Name the kernel instead.
#
# Keep Version in step with dkms.conf's PACKAGE_VERSION — that file is the source of
# truth, and the module compiles its value in as MODULE_VERSION.
# Add a %changelog entry with each version (release dates are fine here).

%global kmod_name snd-clarett

# An akmod build compiles nothing — it only repackages the source RPM — so the debugsource
# package comes out empty and rpmbuild treats that as an error. Kernel-module debuginfo is
# of little use out of tree anyway (a kernel debug build is what you actually want), so
# turn it off for both build modes rather than making it conditional.
%global debug_package %{nil}

Name:           %{kmod_name}-kmod
Version:        0.7.6
Release:        1%{?dist}
Summary:        Focusrite Clarett/Red (Thunderbolt) ALSA kernel module

License:        GPL-2.0-only
URL:            https://github.com/JustALawnGnome7/snd-clarett
Source0:        %{kmod_name}-%{version}.tar.gz

BuildRequires:  kmodtool
# %%{_udevrulesdir}
BuildRequires:  systemd-rpm-macros
# Only needed when actually compiling a module. An akmod-only build ships source, so it
# neither has nor needs a kernel tree; %%{kernels} being set is how kmodtool signals that
# a real per-kernel build is happening.
%{!?kernels:BuildRequires: gcc, make, kernel-devel}

# kmodtool writes the per-kernel subpackage stanzas and the akmod stanza into the spec.
%{expand:%(kmodtool --target %{_target_cpu} --kmodname %{name} %{?buildforkernels:--%{buildforkernels}} %{?kernels:--for-kernels "%{?kernels}"} 2>/dev/null)}

%description
An ALSA driver for Focusrite's Clarett and Red Thunderbolt audio interfaces. One module
covers the Clarett 2Pre, 4Pre, 8Pre and 8PreX and the Red 8Line, and detects the model at
probe from the stream geometry the device reports.

The module provides PCM capture and playback, DIN MIDI, and an FCP hwdep transport; the
mixer, routing and preamp controls are created in userspace by fcp-server over that
transport, the same split the mainline 4th-generation Scarlett driver uses.

This driver was produced by clean-room reverse engineering and is not affiliated with or
endorsed by Focusrite.

# Not optional decoration: kmodtool puts `Requires: %%{name}-common` on every kmod and akmod
# subpackage it generates, so without this the packages build but will not install.
%package -n %{name}-common
Summary:          Documentation and udev configuration shared by every %{kmod_name} package

%description -n %{name}-common
Documentation for the %{kmod_name} kernel module, and the udev rules that name each card by
model in PipeWire and the desktop. Shared by the per-kernel kmod packages and by the
akmod, and installed as a dependency of those; there is no reason to install it on its own.

%files -n %{name}-common
%license %{kmod_name}-%{version}/LICENSE
%license %{kmod_name}-%{version}/LICENSES/Linux-syscall-note.txt
%doc %{kmod_name}-%{version}/README.md
%doc %{kmod_name}-%{version}/DEVELOPMENT.md
%{_udevrulesdir}/79-clarett-naming.rules

%prep
%{?kmodtool_check}
kmodtool --target %{_target_cpu} --kmodname %{name} %{?buildforkernels:--%{buildforkernels}} %{?kernels:--for-kernels "%{?kernels}"} 2>/dev/null

# -c -T -a 0: unpack into a fresh directory without an implicit top-level %%setup, because
# one source tree has to be copied per kernel being built for.
%setup -q -c -T -a 0

for kernel_version in %{?kernel_versions}; do
    cp -a %{kmod_name}-%{version} _kmod_build_${kernel_version%%%%___*}
done

%build
# %%{kernel_versions} entries are "<uname -r>___<path to the build tree>". Empty for an
# akmod-only build, so this loop correctly does nothing there.
for kernel_version in %{?kernel_versions}; do
    make %{?_smp_mflags} -C _kmod_build_${kernel_version%%%%___*} \
         KDIR="${kernel_version##*___}"
done

%install
# Unconditional, and outside the loop below: an akmod build compiles nothing and runs no
# per-kernel iteration, but its -common package still has to carry the configuration file.
install -D -m 644 %{kmod_name}-%{version}/udev/79-clarett-naming.rules \
    %{buildroot}%{_udevrulesdir}/79-clarett-naming.rules

for kernel_version in %{?kernel_versions}; do
    install -D -m 755 _kmod_build_${kernel_version%%%%___*}/%{kmod_name}.ko \
        %{buildroot}%{kmodinstdir_prefix}${kernel_version%%%%___*}%{kmodinstdir_postfix}/%{kmod_name}.ko
done
# Supplied by kmodtool; packages the source RPM under /usr/src/akmods for the akmods
# service to rebuild against future kernels.
%{?akmod_install}

%changelog
* Thu Dec 31 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.7.6-1
- Refuse to erase or write a unit's recovery firmware

* Thu Dec 31 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.7.5-1
- Take MIDI, the clock sources and front-panel events only from what the
  unit reports: no more defaults per product family
- Create a MIDI device only on a unit that reports MIDI ports
- Drop the front-panel firmware version from the kernel log line

* Tue Dec 29 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.7.4-1
- Name the Red 8Pre, Red 4Pre and Red 16Line by their expected model IDs
  (not yet confirmed on a unit), and name the RedNet family

* Tue Dec 22 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.7.3-1
- Stop the stream engine at a point where it cannot hang: a stop at the
  wrong moment, at any sample rate, could leave a unit silent until the
  driver reset it

* Tue Dec 22 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.7.2-1
- Let the stream engine finish starting before it is stopped: a stream
  closed at once could leave the unit reading from address 0 or its engine
  stuck, as when a sound server probes a new card

* Tue Dec 22 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.7.1-1
- Fix a mutex taken in interrupt context while a stream runs, every two
  seconds (in every version since 0.5.0)

* Tue Dec 22 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.7.0-1
- Needs the matching fcp-server and device maps (the snd_clarett branch
  of the fcp-support fork)
- Deliver Clarett capture in the device's channel order: the loopback
  pair is on channels 11-12 (5-6 on the 2Pre), and the channels after it
  are two higher than before
- Leave the unit's settings to fcp-server: the driver no longer saves
  them to flash, follows the front-panel knob or writes the 8PreX's
  meter tables
- Take everything per model from the unit, in place of a model table; the
  "Clarett:<model>" card component and /proc/asound/cardN/clarett are
  removed
- Drop SNDRV_PCM_INFO_BATCH, so PipeWire can schedule the card on its
  timer outside the Pro Audio profile
- Read the stream position from the unit less often
- Report a capture engine fault in the stream telemetry

* Fri Dec 11 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.6.0-1
- Publish the model ID the unit reports: as an ALSA card component,
  FCP<family>:<model>, and as the sound card attributes fcp_family and
  fcp_model
- Name each model in udev, and so in PipeWire and the desktop, from
  those attributes (79-clarett-naming.rules), in place of the
  WirePlumber rules, which are removed
- Reset the unit straight after a stream stop that leaves the stream
  engine busy, before the next stream, instead of after that stream
  has failed

* Tue Dec 01 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.5.4-1
- Report the converters' latency, from the unit's own figures, in each
  direction's ALSA delay
- Reset a unit whose stream engine stops raising periods, once the
  stream has closed, so the next stream works without a power cycle;
  a reset through sysfs now works with the driver bound
- Stop the stream engine as the vendor driver does

* Tue Nov 24 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.5.3-1
- Ignore an all-ones read of the interrupt's notification register: a
  failed PCIe read could otherwise complete the command in flight and
  relay every event to fcp-server

* Tue Nov 24 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.5.2-1
- Decide whether to create the MIDI device from the unit's own report
  of its MIDI ports (MIDI_INFO), with the model table as the fallback
  and a cross-check

* Tue Nov 24 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.5.1-1
- Send MIDI output from the device's transmit-ready interrupt instead
  of polling the UART: the output trigger writes until the FIFO is
  full, the interrupt refills it, and the interrupt is disabled once
  nothing is left to send. Nothing touches the UART while no output is
  queued, and output runs at the wire rate
- Acknowledge every MIDI interrupt, not only those that bring received
  data

* Mon Nov 23 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.5.0-1
- Service the stream from the interrupt: the vec0 handler reads the
  0x100 summary and every cause block once per interrupt (which also
  acknowledges the period), and its thread copies capture, fills
  playback and signals ALSA. The clarett-svc kernel thread and its
  timers are gone; an hrtimer backstop sweeps only if an interrupt is
  missed
- Fill playback when the application writes (.ack) as well as at each
  period event, and read the ring positions in .pointer
- Start capture on the same period event as playback, so a linked
  duplex stream has no period of offset: the round trip is the
  application's lead plus 32 frames plus the converters
- Refuse hwdep reply requests larger than the 1024-byte mailbox payload

* Thu Nov 19 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.4.2-1
- Report a live stream position between period events, in both
  directions: the servicer follows each ring block's position register
  wherever it already reads the device (at least every millisecond), so
  ALSA's position moves in 16-frame steps instead of a period at a time.
  Capture copies the ring into the ALSA buffer up to that position, and
  playback fills and checks a stream's start against it
- Count the playback engine running dry (bit 4 of the 0x100 summary
  register) as underrun= in the servicer telemetry, logged at info like
  an overrun, instead of reporting it as an unknown bit
- Correct the comments on the ring-block vectors, the engine level
  register and the MIDI FIFO sizes and TX ready threshold
* Tue Nov 17 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.4.1-1
- Size the stream from what the device reports: the rings, descriptors
  and PCM follow its STREAM_INFO geometry, the offered rates follow the
  speed bands it answers, and the model table only identifies the unit
- Identify the model by the device's MODEL_ID where it answers, and let
  a unit no table entry claims attach on its family's defaults instead
  of refusing it
- Build the Clock Source items from the device's own clock list. On the
  Clarett 2Pre S/PDIF is now value 4, the value the device lists; on the
  8PreX and Red the external items are named ADAT1, ADAT2 and Word Clock,
  as the device names them, so a saved state on one of those restores
  once to Internal
- Take the capture loopback pair's position from the device's channel
  list, with the model table as fallback and cross-check
- Fix the mailbox response buffer, and the largest hwdep response, at
  4 KB on every page size
- Report the 0x100 summary register's bits in the servicer telemetry,
  ignoring dead-link (all-ones) reads
* Fri Nov 13 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.4.0-1
- Take the data plane's period events from the interrupt: the device
  raises one per period on MSI vector 0, so the stream servicer is woken
  rather than polling the period block every ~150 microseconds. The
  servicer still reads the period register itself, since that read is
  how a period is acknowledged. On a 60-channel capture it now costs
  4.0%% of a core at a 512-frame period against 11.3%% polling
- Keep the playback refill on its own cadence, so a client holding a
  lead of a few frames is unaffected by the above
- Require MSI: the probe fails if the vectors cannot be allocated or
  hooked, and the polled mailbox completion cycle is gone. It was never
  exercised on hardware, since no unit has come up with fewer than its
  four vectors
- Warn when a stream's engine raises no period event at all, a state
  the device can enter and hold until it is power-cycled; it was
  previously invisible at the default log level
* Wed Nov 04 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.3.0-1
- Add the standard index, id and enable card parameters
- The Clock Source setting is kept by alsactl's saved state; the
  clock_source parameter is removed
- Remove the remaining tuning and diagnostic parameters: addr_ack_ms,
  enable_midi, enable_pcm, hw_gain_follow, meter_poll_ms, monitor_poll,
  notify_ms, ready_resp_ms, ready_timeout_ms, resp_timeout_ms,
  resp_trace, tx_guard, tx_trace
- Free the level-meter buffers with the card
- Split and reorganise the source into per-subsystem files

* Fri Oct 23 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.2.3-1
- Do not wait for open handles when the device is removed, which froze
  resume when a Thunderbolt chain was lost during system sleep

* Fri Oct 23 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.2.2-1
- Discard the stale MIDI input a unit returns after system sleep

* Wed Oct 21 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.2.1-1
- Support system sleep: suspend to idle, suspend to RAM and hibernation

* Mon Oct 19 2026 Miles Ramage <miles.ramage@yahoo.com> - 0.2.0-1
- Add the Red 16Line, 4Pre and 8Pre; Red 8Line up to 192 kHz
- Mailbox completes on the interrupt phase bits; device events relayed
  as the notification word; no periodic polling when idle
- Recover from a late mailbox response; refused commands fail cleanly
- Faster attach: wait for the response-address acknowledgement
- S/MUX capture widths read from the device; Clarett capture channels
  ordered to match the router's PCM names
- Clock Source changes apply at once, even while streaming
- Real firmware versions in the probe line; serial in sysfs
- MIDI: TX flow control, one-pass RX drain, packed RX words decoded
- Playback: every frame from the start, TX guard one fragment (16 frames),
  one buffer ceiling for both directions
- Fewer module parameters
