/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Focusrite Clarett/Red (Thunderbolt) ALSA driver — shared definitions.
 *
 * Register map, FCP framing and control offsets/commands come from clean-room
 * reverse engineering of the device's host interface.
 */
#ifndef CLARETT_H
#define CLARETT_H

#include <linux/types.h>
#include <linux/bitmap.h>	/* DECLARE_BITMAP — shadow_known */
#include <linux/mutex.h>
#include <linux/spinlock.h>	/* spinlock_t — interrupt sweep, MIDI RX */
#include <linux/ktime.h>	/* ktime_t — interrupt sweep telemetry */
#include <linux/hrtimer.h>	/* struct hrtimer — the stream backstop */
#include <linux/interrupt.h>	/* irqreturn_t — the IRQ thread */
#include <linux/pci.h>
#include <linux/atomic.h>
#include <linux/wait.h>		/* wait_queue_head_t — hwdep relay */
#include <linux/workqueue.h>
#include <linux/lcm.h>		/* lcm() — fragment alignment */
#include <linux/string.h>	/* memcpy/memset */
#include <linux/log2.h>		/* roundup_pow_of_two() — slots */
#include <linux/math64.h>	/* div_u64() — tick-late threshold */
#include <linux/minmax.h>	/* max_t() — same */
#include <sound/core.h>

struct snd_kcontrol;
struct snd_pcm;
struct snd_pcm_substream;
struct snd_rawmidi;
struct snd_rawmidi_substream;

/* --- BAR0 register map --------------------------------------------------- */
#define CLARETT_BAR              0
/* mirrors appspace offset 12, the FPGA version word */
#define REG_CAPS                 0x000
/* read-to-clear; bit DONE = mailbox complete */
#define REG_IRQ0_CAUSE           0x100
/* initialised to 0xf000003f */
#define REG_IRQ0_ENABLE          0x104
/* read-to-clear; carries the notify mask */
#define REG_NOTIFY_CAUSE         0x400
/* write 1 = submit, 2 = ack/clear prior */
#define REG_DOORBELL             0x408
/* GET-response DMA buffer bus address (low 32) */
#define REG_DMA_ADDR_LO          0x410
/* DMA buffer bus address (high 32) */
#define REG_DMA_ADDR_HI          0x414
/* FCP request mailbox */
#define REG_MBOX                 0x8020

/*
 * DIN MIDI UART (register PIO; see clarett_midi.c). REG_MIDI_DATA carries up to
 * 3 bytes packed low->high with a byte count in the top byte, both ways (an RX
 * count of 0 = FIFO empty). REG_MIDI_STATUS's low byte reads 0x0a for a receive
 * interrupt and 0x08 for a transmit-ready one: bit 3 is "MIDI interrupt
 * pending", bit 1 receive data. Writing MIDI_IRQ_ACK_VAL to REG_MIDI_ACK
 * acknowledges either. MIDI_TX_READY must gate every TX write.
 */
/* MIDI status: interrupt code, TX ready, the enables below */
#define REG_MIDI_STATUS          0x500
/*
 * Write-only. MIDI_IRQ_ACK_VAL acknowledges the MIDI interrupt; bits 24-31 and
 * bit 4 written here SET the same bits of REG_MIDI_STATUS, and written to
 * REG_MIDI_CLR clear them.
 */
#define REG_MIDI_ACK             0x504
#define REG_MIDI_CLR             0x508
/* TX and RX: (count<<24)|(b2<<16)|(b1<<8)|b0 */
#define REG_MIDI_DATA            0x58c
/* -> REG_MIDI_ACK: acknowledge the MIDI interrupt (receive or transmit) */
#define MIDI_IRQ_ACK_VAL         0x8
/*
 * bit24 of REG_MIDI_STATUS, set via REG_MIDI_ACK and cleared via REG_MIDI_CLR:
 * the transmit-ready interrupt enable. While it is set, MIDI_TX_READY raises
 * the MIDI interrupt; it behaves like a level: an ack while the FIFO is ready
 * raises it again at once, so it is cleared once nothing is left to send.
 * Bits 25-31 enable other sources, true at idle and not decoded; never set.
 */
#define MIDI_TX_IRQ_EN           0x01000000u
/* packed word: byte count in bits 24-31 */
#define MIDI_COUNT_SHIFT         24
/* most MIDI bytes one packed word carries */
#define MIDI_WORD_BYTES          3
/*
 * bit16 of REG_MIDI_STATUS: the TX FIFO can accept another word. A word written
 * while it is clear is DISCARDED.
 */
#define MIDI_TX_READY            0x00010000u
/*
 * TX ready threshold (4 bits): MIDI_TX_READY is set while the 16-word TX FIFO
 * has more than this many words free. Written MIDI_TX_THRESH_VAL at attach,
 * as the vendor does. 0x514 next to it reads 0x847 on every unit and fits a
 * description of the block (log2 of the 128-word RX and 16-word TX FIFOs, 8
 * data bits); nothing uses it.
 */
#define REG_MIDI_TX_THRESH       0x510
#define MIDI_TX_THRESH_VAL       0x8
/* words the TX FIFO is sure to take while MIDI_TX_READY is set */
#define MIDI_TX_BURST            (MIDI_TX_THRESH_VAL + 1)

/*
 * Data-plane streaming registers. Two structurally identical ring blocks:
 * block 0 (0x200) playback, block 1 (0x300) capture. Their events arrive on
 * MSI vector 0 like every other interrupt (see CLARETT_NUM_VECTORS).
 */
/* stream-start writes 0x10 */
#define REG_STREAM_IRQ_CFG       0x108
/* stream-start writes 0x1e70700 */
#define REG_STREAM_IRQ_CFG2      0x10c
/* stream-start writes 0x7 then 0x0 */
#define REG_STREAM_IRQ_ARM       0x110
/* ring block 0; +0x00 = cause (read-to-clear) */
#define STREAM_BLK0              0x200
/* ring block 1 */
#define STREAM_BLK1              0x300
/* channel count = 0x1c (28) */
#define   STREAM_OFF_CHANS       0x04
/* IRQ period in bytes (0x1c0) */
#define   STREAM_OFF_SIZE        0x08
/* enable bit    = 1 */
#define   STREAM_OFF_CTRL        0x0c
/* ring base bus address low 32 */
#define   STREAM_OFF_BASE_LO     0x10
/* ring base bus address high 32 */
#define   STREAM_OFF_BASE_HI     0x14
/*
 * The engine's working level (read-only): it holds steady while the engine
 * keeps up, reads zero before the engine has fetched anything, and reaches
 * zero on the playback block when that engine runs dry
 * (IRQ0_CAUSE_TX_UNDERRUN). Its unit is not known; it is not a ring position.
 * +0x1c holds its minimum since the last read (unused).
 */
#define   STREAM_OFF_PTR         0x18
/*
 * The engine's ring position in 16-frame units (read-only, live, not cleared
 * by reading), zero at arm; its width is the ring's length in units. It runs
 * from zero to one period ahead of the counter last latched from 0x300. It
 * gives .pointer the position between period events, and capture is copied up
 * to it.
 */
#define   STREAM_OFF_POS         0x20
/* 8PreX: 28 PCM channels/direction (populates clarett_8prex) */
#define STREAM_CHANS             0x1c
/*
 * Descriptor ring. 0x210/0x214 (and 0x310/0x314) point at a table of bare
 * 8-byte little-endian bus addresses, the last one flagged
 * (clarett_build_rings); each entry is one DMA fragment of 16 frames of S32_LE
 * (24-bit MSB-justified) interleaved samples (frame stride = channels * 4).
 * Each direction lays CLARETT_STREAM_NDESC entries; the per-direction geometry
 * is the clarett_pcm_* helpers below struct clarett. STREAM_CHANS is the
 * 8PreX's width, used by its model entry.
 */
/* descriptors per ring (model-independent) */
#define CLARETT_STREAM_NDESC     256
/*
 * Sanity bound on a reported stream width, per direction. The widest seen is
 * 64 (the Red range); a reply above this is treated as garbage, not as a
 * device to size 256 fragments for.
 */
#define CLARETT_MAX_STREAM_CHANS 128

/* --- PCM (data plane) --------------------------------------------------- */
/* default rate, all models (see clocking enum) */
#define CLARETT_PCM_RATE         48000

/* FCP mailbox header layout, relative to REG_MBOX */
#define MBOX_CMD                 0x00 /* bit31 = execute flag | opcode */
#define MBOX_SIZESEQ             0x04 /* size (low 16) | seq (high 16) */
#define MBOX_ERROR               0x08
#define MBOX_PAD                 0x0c
#define MBOX_DATA                0x10

#define CMD_EXEC_FLAG            0x80000000u
/*
 * REG_IRQ0_CAUSE (0x100) is a SUMMARY of the four cause blocks, not a cause
 * block itself: its top nibble carries one bit per block, which REG_IRQ0_ENABLE
 * enables as 0xf0000000. Established from vendor traces of all five models
 * (~150k reads, in which only five distinct values ever appear):
 *
 *   bit31  block 1 (0x300), the stream period event. Agrees with 0x300's own
 *          bit31 in 45905 of 45910 sweeps; every exception is this bit clear
 *          with 0x300 set, which is an event landing between the two reads.
 *   bit30  block 0 (0x200), the playback engine. CONFIRMED on hardware by
 *          giving the TX ring the periodic IRQ marker the RX ring carries
 *          (a scratch build): 0x200 then reports an event and an advancing
 *          counter exactly as 0x300 does, and this bit appears with it --
 *          once reading 0x40000000 alone. It is silent in normal operation
 *          because nothing marks a TX descriptor, so the playback engine
 *          raises no cause: see CLARETT_DESC_WRAP_TX, which sets bit0 (wrap)
 *          on the last entry and never bit1 (IRQ).
 *   bit29  0x400, the mailbox phase and the device events ("DONE"). It
 *          reflects "0x400 has bits pending", so the vec0 ISR must read 0x100
 *          FIRST while a command is in flight (clarett_irq_event()).
 *   bit28  0x500, MIDI: receive data, or transmit ready while MIDI_TX_IRQ_EN
 *          is set. Seen in exactly one capture, a MIDI receive, where its 70
 *          reads match that trace's 70 MIDI acks one for one.
 *
 * The low bits are a different class: bits 0-3 appear only ever TOGETHER, as
 * 0xf, exactly once per stream stop (the write of 0 to REG_STREAM_IRQ_ARM) in
 * all ten captures that stream -- 68 stops, 68 appearances -- and the vendor
 * clears them by writing 0xf back, which is what clarett_engine_program() does
 * at arm: it clears what the previous stop left standing. The servicer never
 * sees them, being stopped before that write.
 *
 * bit4   the playback engine has run dry: its descriptor fetch fell behind
 *        the sample clock. Established on hardware (Red 8Line) by making the
 *        engine consume descriptors eight times faster than the clock
 *        (REG_STREAM_IRQ_CFG = 2): the playback block's level (STREAM_OFF_PTR)
 *        fell to zero and stayed there, this bit appeared with it, and vector
 *        0 fired once per descriptor (~25,000/s). At four times the engine
 *        kept up and none of the three happened. A host that is late
 *        refilling the ring cannot raise it: the device has no ownership bit
 *        and plays whatever the ring holds.
 * bit5   the capture engine has failed. Established the same way (Red 8Line,
 *        REG_STREAM_IRQ_CFG = 2 at 96 kHz): the capture block's level held
 *        its usual value on every period interrupt, then within 114 us
 *        (five descriptors) this bit raised an interrupt of its own, off
 *        the period beat, and the level read 0x1ff, its reset value, not a
 *        count. It did so in three runs of three; at four times the rate,
 *        or at 48 kHz, it never appeared. Left running, the engine took the
 *        PCIe link down about 100 ms later; stopped at once, the next stream
 *        was fine.
 *        Whether a backlog of capture writes to the host causes it is not
 *        visible in any register.
 *
 * Neither bit can occur at the vendor's REG_STREAM_IRQ_CFG = 0x10, which is
 * all the driver writes. Nor are they the period-overrun error they were once
 * suspected of being: driven to 26 device-flagged overruns at the cadence
 * floor (a 16-frame period at 48, 96 and 192 kHz, capture and duplex), this
 * register showed nothing but bits 31 and 29. The overrun is reported where it
 * always was, in the block's own cause word (CLARETT_CTR_OVERRUN in 0x300).
 * The interrupt sweep counts bits 4 and 5 (underrun= and rxfault= in the
 * servicer telemetry), ORs every value it reads into cause=, and reports any
 * bit outside IRQ0_CAUSE_KNOWN at info, so the next new one says so.
 *
 * Reading 0x100 is not what re-arms the interrupt: with nothing reading it,
 * the device still raised one MSI per period event (Red 8Line, 60ch duplex,
 * periods 64 and 512). And bit28 is set on every interrupt that brings MIDI
 * data (Clarett 8PreX, a cable loop), which is also the only time the vendor
 * driver reads the MIDI FIFO. So the sweep (clarett_irq_sweep()) reads 0x100
 * first and then only the blocks it flags.
 */
/*
 * 0x100 bits whose meaning is established (above). bit30 is included although
 * the shipped driver cannot raise it -- nothing marks a TX descriptor -- so
 * that a build which does mark them is not told its own doing is unknown.
 */
#define IRQ0_CAUSE_RX            0x80000000u	/* 0x300 */
#define IRQ0_CAUSE_TX            0x40000000u	/* 0x200 */
#define IRQ0_CAUSE_NOTIFY        0x20000000u	/* 0x400 */
#define IRQ0_CAUSE_MIDI          0x10000000u	/* MIDI receive/transmit */
#define IRQ0_CAUSE_TX_UNDERRUN   0x00000010u
#define IRQ0_CAUSE_RX_FAULT      0x00000020u
#define IRQ0_CAUSE_KNOWN         0xf000003fu
#define DOORBELL_SUBMIT          1
#define DOORBELL_ACK             2

/*
 * MSI: the device delivers EVERY interrupt on vector 0 — the mailbox's
 * command phase, the device events, and the data plane's period events
 * alike. 0x400 tells the first two apart; a period event raises no bit
 * there at all, so the period cause and counter are read from 0x300 (by the
 * interrupt sweep, which wakes the servicer). Established on hardware (Red
 * 8Line, 60ch) by counting each vector's interrupts across a capture at two
 * ALSA period sizes: vec0 rose by 1.009 and 1.001 interrupts per device
 * period event at 512- and 64-frame periods — an eightfold change in cadence
 * — while vec1, vec2 and vec3 stayed at exactly zero. The vendor driver
 * handles it the same way: a sweep of 0x100 and the cause blocks after every
 * vector 0 interrupt.
 */
#define CLARETT_NUM_VECTORS      4
/* the device signals control events on vec0 */
#define CLARETT_VEC_EVENT        0

/*
 * REG_NOTIFY_CAUSE (0x400), read-to-clear, carries two populations of bits.
 * Bits 0 and 1 are the mailbox command phase: bit0 = request accepted (also
 * raised once, with no command in flight, to acknowledge the response-buffer
 * address), bit1 = response DMA landed. The bits above them are device events,
 * and they ARE the notification word: on a Clarett, bit21 = dim/mute and bit22
 * = monitor (the vendor descriptors' notification masks), bit3 = sync state
 * changed. The Red range reuses bits 21-22 with other meanings: its descriptors
 * give one bit per category of control (NOTIFY_EV_RED_*), so what a bit means
 * depends on the family.
 *
 * So only the event bits may be relayed as a notification; relaying the phase
 * bits would make every command look like a front-panel change.
 */
/* bit0 — request accepted / address acknowledged */
#define NOTIFY_REQ_ACCEPTED      0x00000001u
/* bit1 — response DMA landed */
#define NOTIFY_RESP_LANDED       0x00000002u
#define NOTIFY_PHASE_MASK        (NOTIFY_REQ_ACCEPTED | NOTIFY_RESP_LANDED)
#define NOTIFY_EVENT_MASK        (~NOTIFY_PHASE_MASK)
/* bit3  — sync state changed */
#define NOTIFY_EV_SYNC           0x00000008u
/* bit21 — dim/mute */
#define NOTIFY_EV_DIM_MUTE       0x00200000u
/* bit22 — monitor (front-panel knob) */
#define NOTIFY_EV_MONITOR        0x00400000u
/*
 * The Red range's event bits, from its device descriptors' notification masks;
 * its device maps' notify-client masks are written against these. Temperature
 * fires every ~5 s while idle.
 */
/* bit21 — preamp gain */
#define NOTIFY_EV_RED_INPUT_GAIN     0x00200000u
/* bit22 — the other input settings */
#define NOTIFY_EV_RED_INPUT_OTHER    0x00400000u
/* bit23 — output and knob-group gain, mute, dim */
#define NOTIFY_EV_RED_OUTPUT         0x00800000u
/* bit24 — unit-wide settings */
#define NOTIFY_EV_RED_GLOBAL         0x01000000u
/* bit25 — stored Dante settings */
#define NOTIFY_EV_RED_DANTE_PERSIST  0x02000000u
/* bit26 — live Dante state */
#define NOTIFY_EV_RED_DANTE_VOLATILE 0x04000000u
/* bit30 — temperature (8Line and 16Line) */
#define NOTIFY_EV_RED_TEMPERATURE    0x40000000u

/* Monitoring config region re-read on a notification. */
#define MONITOR_CFG_OFFSET       24
/* 24..115: the Clarett's gains, HW bits and knob */
#define MONITOR_CFG_LEN          92
/* the front-panel knob's level; read-only reflection */
#define MONITOR_VOLUME_OFFSET    112

/*
 * DATA_CMD{5}: persist the app config to flash, issued alone. A control commit
 * (DATA_CMD{activate}) applies a change live but not across a power cycle.
 * Issued on a debounce (CLARETT_SAVE_DELAY_MS), to spare the flash.
 */
#define FCP_ACTIVATE_PERSIST     5

/*
 * Per-output "follow the monitor section" enable bits (command 3): the global
 * Mute (24) / Dim (28) affect only an output whose bit is set. The driver sets
 * the two monitor outputs' bits at probe, as the USB unit behaves. One bit per
 * output, so they are read-modify-written from the seeded shadow
 * (clarett_seed_shadow).
 *   byte 72: enable-hardware-mute (Monitor Out 1 = bit0, Monitor Out 2 = bit1)
 *   byte 73: enable-hardware-dim  (Monitor Out 1 = bit2, Monitor Out 2 = bit3)
 */
#define HWEN_ACTIVATE            3
/* enable-hardware-gain (SW/HW) base; byte 52+(out/2)*4, bit out%2 */
#define HWEN_GAIN_OFFSET         52
/* DATA_CMD code committing an output gain byte (out_gains[].offset) */
#define OUT_GAIN_ACTIVATE        1
#define HWEN_MUTE_OFFSET         72
#define HWEN_DIM_OFFSET          73
/* Monitor Out 1-2 mute enables */
#define HWEN_MONITOR_MUTE_MASK   0x03
/* Monitor Out 1-2 dim enables */
#define HWEN_MONITOR_DIM_MASK    0x0c

/*
 * Hardware-meter source select (@184, DATA_CMD activate 8) + the per-band
 * channel index tables written alongside it (@136 / @146 / @156 for single /
 * double / quad speed, 10 bytes each). Enum is a bitmask value: Analogue=1 /
 * S/PDIF=2 / ADAT1=4 / ADAT2=8.
 */
#define METER_SOURCE_OFFSET      184
#define METER_SOURCE_ACTIVATE    8
#define METER_TABLE_L_OFFSET     136
#define METER_TABLE_M_OFFSET     146
#define METER_TABLE_H_OFFSET     156
#define METER_TABLE_LEN          10

/*
 * Unit identity. BAR0 0x010/0x014 and the header at 0x8000 read the same
 * placeholder words on every unit (a "serial" 0x000012345678abcd and two
 * "firmware" words that decode as dates), so the driver takes nothing from
 * them. The real values: the firmware versions are appspace words (App at 8,
 * the FPGA build in the low 16 bits of 12, a Red's front panel at 20), as the
 * device descriptors give them; the serial is the first line of the App_Env
 * flash segment, "SERIAL_NO = <digits>".
 */
#define APPSPACE_FW_APP          8
#define APPSPACE_FW_FPGA         12
#define APPSPACE_FW_FRONT        20
/* {} -> {u32 total size, u32 segment count, u8[4]} */
#define FCP_FLASH_INFO           0x004000
/* {u32 index} -> {u32 size, u32 flags, char name[16]} */
#define FCP_FLASH_SEGMENT_INFO   0x004001
/* {u32 segment, u32 offset, u32 len} -> len bytes */
#define FCP_FLASH_READ           0x004005
#define CLARETT_SERIAL_LEN       16

/* FCP "big" opcodes (low bits of cmd); == scarlett2 USB values */
#define FCP_GET_DATA             0x800000
#define FCP_SET_DATA             0x800001
#define FCP_DATA_CMD             0x800002

/*
 * GET_METER (0x001001): read the level meters, payload {u16 0, u16 count, u32
 * 1}. Read on demand by the Level Meter control.
 */
#define FCP_GET_METER            0x001001

/*
 * Minimum spacing between the meter control's GET_METER reads; between them its
 * .get serves the cached levels, however often a GUI reads. 40 ms is just under
 * alsa-scarlett-gui's default 20 Hz Levels rate, whose 50 ms timer can fire a
 * little early: a 50 ms cache answered every other read from the cache.
 */
#define CLARETT_METER_CACHE_MS   40

/*
 * Debounced flash persist: one DATA_CMD{PERSIST} this many ms after the last
 * control change, as scarlett2's 2 s save debounce. See clarett_save_work().
 */
#define CLARETT_SAVE_DELAY_MS    2000

/*
 * Minimum gap between notification wakes to fcp-server, and the delay before
 * the knob follow. Each wake costs fcp-server a re-read of every notifiable
 * control the event matches. A turning monitor knob raises its event dozens of
 * times a second; 50 ms collapses that to one re-read per 50 ms, which still
 * tracks the knob smoothly.
 */
#define CLARETT_NOTIFY_MS        50

/* SET_CLOCK: payload {u32 sample_rate, u32 clock_source}. */
#define FCP_SET_CLOCK            0x006003
/*
 * Clock-source enum values, for the model tables (the fallback when the device
 * does not answer CLOCK_LIST). The 2Pre lists S/PDIF as 4, its optical input,
 * which locks to S/PDIF or ADAT alike; 3, which the other Claretts list, also
 * selects S/PDIF there but is not what the vendor sends. Sync Status tells
 * whether one locked, not the audio: S/PDIF and ADAT arrive on their capture
 * channels whatever the clock source.
 */
#define CLARETT_CLOCK_ADAT       0 /* "ADAT 1" on the 8PreX and Red 8Line */
/* the second ADAT port (ADAT 9-16 In), 8PreX and Red */
#define CLARETT_CLOCK_ADAT2      1	/* the second ADAT port */
/* the word clock BNC input, 8PreX and Red */
#define CLARETT_CLOCK_WORDCLOCK  2
#define CLARETT_CLOCK_SPDIF      3	/* all models */
/*
 * Red only (unrelated to the 2Pre's 4): the unit follows its Dante module's
 * clock. Sync Status cannot show whether a Dante leader is present: a module
 * with none elects itself and stays locked.
 */
#define CLARETT_CLOCK_DANTE      4
/* Red only: the Pro Tools Loop Sync In BNC, separate from Word Clock In */
#define CLARETT_CLOCK_LOOPSYNC   5
#define CLARETT_CLOCK_INTERNAL   24
#define CLARETT_DEFAULT_RATE     48000

/*
 * CLOCK/SYNC category (0x006xxx, fcp-server's FCP_OPCODE_CATEGORY_SYNC) —
 * QUERIES, not commands:
 *
 *   0x006004   sync lock status (fcp-server's SYNC_READ)
 *   0x006005   current rate
 *   0x006000   caps/bitmask (undecoded)
 *   0x006001/2/3  rates
 *
 * The stream handshake issues SYNC_READ and SYNC_RATE; they enable nothing, but
 * their answers are worth logging. The rate readbacks persist across a driver
 * reload, so probe seeds cur_rate from the configured one (FCP_SYNC_RATE_CFG).
 *
 * FCP_SYNC_READ is a bitfield: bit 0 = locked, bit 1 = lock was lost since the
 * last read (a latch, cleared by reading it; gaining lock does not set it). The
 * re-clock at every arm drops the lock for a moment, so the first read after a
 * stream starts can show the latch. A lock indicator must test bit 0, not
 * "non-zero".
 *
 * The rate queries differ the same way: 0x006002 returns the configured rate,
 * while FCP_SYNC_RATE (0x006005) returns the rate the clock is actually running
 * at -- equal when locked, but 192000 on an external source with no signal.
 */
#define FCP_SYNC_READ            0x006004 /* lock status bitfield */
#define FCP_SYNC_RATE            0x006005 /* u32 rate the clock is running at */
#define FCP_SYNC_RATE_CFG        0x006002 /* u32 configured rate */

/*
 * STREAM_INFO {u8 speed_band} -> {u16 playback_ch, u16 capture_ch, u32 a,
 * u32 b, u32 0, u32 0, u32 0}: the device's stream geometry at single (0),
 * double (1) and quad (2) speed. The band-0 pair identifies the model
 * (clarett_detect_model()); the capture word at bands 1 and 2 is how many
 * leading capture channels the device still writes once ADAT S/MUX has
 * removed some (clarett_read_rx_live()). a + b matches the measured analogue
 * round-trip converter latency in frames at that band (28/24/23 on the
 * 8Pre). Which word is the output and which the input has not been measured;
 * the driver takes a as playback and b as record, from the field order, and
 * reports each as that direction's runtime delay (clarett_pcm_pointer()). The
 * request must be exactly one byte; a band past 2 is refused.
 *
 * The host issues only what the stream path needs: SET_CLOCK and the sync
 * queries at every arm (clarett_stream_handshake()), 0x006002 among them.
 */
#define FCP_STREAM_INFO          0x007001
#define CLARETT_SPEED_BANDS      3
/* converter latency past this (frames) is taken as a bad reply, not reported */
#define CLARETT_MAX_CONV_FRAMES  256
#define FCP_GET_62               0x006002

/*
 * MODEL_ID {u32 offset, u32 len} reads a 12-byte identity record
 * {u32 family, u32 model, u32 (undecoded, 0 on the Claretts read)}; a range
 * past byte 12 is refused. Family 1 is the Clarett line, 2 the Red range, and
 * the model word differs on every model read (struct clarett_model's
 * id_family/id_model). The vendor driver asks it ({0, 8}) before anything
 * else; probe asks it straight after STREAM_INFO. Thunderbolt firmware only:
 * a USB Clarett refuses it.
 */
#define FCP_MODEL_ID             0x800005
#define MODEL_ID_FAMILY_CLARETT  1
#define MODEL_ID_FAMILY_RED      2

/*
 * CLOCK_LIST -> {u16 clock value, u16 name id} per selectable clock source, in
 * the order the vendor software lists them: the value is what SET_CLOCK
 * carries, the name id an entry of the PORT_NAME string table. The 2Pre
 * answers Internal 24, S/PDIF 4, ADAT 0, and the vendor driver sends exactly
 * those values. PORT_NAME {u16 id} -> a name from one fixed table per family,
 * without a NUL: the reply size is its length (the clock names are ids 3-8 on
 * a Clarett, 3-10 on a Red, hence the lookup by the ids CLOCK_LIST gives; past
 * the table, or with any request but two bytes, the device refuses). Probe
 * builds the "Clock Source" control from the two (clarett_read_clock_srcs()).
 */
#define FCP_CLOCK_LIST           0x006000
#define FCP_PORT_NAME            0x005000
/*
 * MIDI_INFO, the info query of FCP category 8 -> {u16, u16}, the unit's DIN
 * MIDI ports: 1 and 1 on every Clarett (one MIDI in, one MIDI out), 0 and 0 on
 * the Red 8Line, which has no MIDI jacks although its register UART answers
 * like a Clarett's. Probe creates the rawmidi from it
 * (clarett_read_midi_ports()). 0x008001 and 0x008002 list the MIDI inputs and
 * outputs, one 12-byte record per port {u8 0, u8 index, u16 PORT_NAME id,
 * u32 3125 (the DIN byte rate), u32 0}: MIDI In and MIDI Out on a Clarett,
 * empty on the Red. So the counts are most likely inputs, then outputs.
 */
#define FCP_MIDI_INFO            0x008000
#define CLARETT_MAX_CLOCK_SRCS   16
#define CLARETT_CLOCK_NAME_LEN   32

/*
 * Other opcodes, for reference; the driver issues none of them itself.
 *   0x006001 {} -> the supported rates as u32s (44100..192000 on the 2Pre);
 *     0x007000 -> 40 bytes, zero on every unit read: identity queries a
 *     normal attach makes.
 *   0x000001 {u16 category} -> one byte: the CAPABILITY READ, non-zero = that
 *     opcode category is live. fcp-server calls it first and refuses the
 *     device unless INIT (0x000) and DATA (0x800) both answer, so it is the
 *     authoritative "is the session up?" test; probe instead waits for the
 *     identity query to answer, the same evidence one command earlier. With a
 *     subsystem id it is also a subsystem enable; 0x000002 accompanies it in a
 *     normal attach.
 *   0x001000/0x002000/0x003000/0x004000: subsystem-count queries;
 *     0x004001/0x004005 subsystem-4 setup.
 *   0x002002 SET_MIX {u16 mix, u16 coeff[30]} and 0x003002 SET_MUX: what a
 *     mixer or routing edit from fcp-server issues. 0x003001 MUX_READ
 *     {u8 offset, u8 pad, u8 count, u8 band} reads the routing back as u32
 *     entries (src << 12 | dst), at most 28 per reply whatever count asks
 *     for.
 *   None of these is needed to stream.
 */

/*
 * STREAM_CHANS_TX/RX {u16 speed band, u16 first, u16 count (ignored)} -> one
 * 16-byte record per playback/capture stream channel at that band, in stream
 * order, from index first to the end of the list (a first past the end is
 * refused):
 * {u8 0, u8 index, u16 port id, u16 port id, u16 port class, u32 0,
 * u32 type}; the two port ids are equal in every record read. Port id and
 * class are PORT_NAME ids (the 2Pre's capture: Input 1-2 class Analog, S/PDIF
 * 1-2, Loop 1-2 class LOOP, then ADAT 1-8; at double and quad speed the same
 * list cut to the S/MUX width). The Red 8Line's classes do not describe its
 * channels (every capture record says Analog), so it has no LOOP entry and
 * keeps its stream order. The request must be exactly six bytes; a band past
 * 2 is refused. The vendor driver sends both after every SET_CLOCK; probe
 * reads the capture list for the loopback pair (clarett_read_rx_layout()).
 */
#define FCP_STREAM_CHANS_TX      0x007002
#define FCP_STREAM_CHANS_RX      0x007003
#define CLARETT_CHAN_REC_BYTES   16
#define CLARETT_PORT_CLASS_LOOP  0x0c

/*
 * Per-model descriptor: what the device does not report about itself (names,
 * config offsets, clock sources, the loopback position, MIDI). One const
 * instance per known model, detected at probe and pinned as clarett.model; a
 * unit no entry claims gets its family's defaults instead
 * (clarett_detect_model) and still streams, since the stream is sized from
 * the device's own geometry.
 * Encodings are per-model — never assume a value carries across models.
 *
 * Every model shares PCI id 1cb5:0002, so the id_table cannot distinguish them;
 * the model is detected from the device's MODEL_ID answer, or its stream
 * geometry (clarett_detect_model).
 */
struct clarett_out_gain {
	const char *name;	/* ALSA control name prefix, e.g. "Monitor 1" */
	u8 offset;		/* config-space byte offset (SET_DATA target) */
};

/*
 * One selectable clock source: the enum value SET_CLOCK carries, and the label
 * the "Clock Source" ALSA control shows. The device lists its own
 * (CLOCK_LIST); a model's table is the fallback if it does not answer.
 */
struct clarett_clock_src {
	const char *name;
	u8 value;
};

struct clarett_model {
	/*
	 * Human-readable model name ("Clarett 8PreX"), also the card shortname.
	 * udev/79-clarett-naming.rules names the model for udev and PipeWire
	 * from its model ID; a new model needs its line there too.
	 */
	const char *name;
	/*
	 * Stable machine-readable model slug ("clarett-8prex"), exposed as the
	 * card component "Clarett:<slug>"; fcp-server keys its per-model maps
	 * on it. Unlike card->id it is never mangled for uniqueness. Keep it
	 * stable.
	 */
	const char *slug;

	/* control plane */
	const struct clarett_out_gain *out_gains;
	int n_out_gains;
	/*
	 * DIN MIDI jacks. Every Clarett has them; the Red range has none,
	 * although the Red's register UART answers like a Clarett's. The
	 * fallback and cross-check for the device's MIDI_INFO.
	 */
	bool has_midi;
	/*
	 * The appspace carries a front-panel firmware version
	 * (APPSPACE_FW_FRONT): the Red range.
	 */
	bool fw_front;
	/*
	 * The 0x400 event bits are this model's notification word, and its
	 * device maps' notify-client masks are written against them. Without
	 * it the relay sends an all-bits wildcard.
	 */
	bool notify_word;
	/*
	 * Thunderbolt generation of the unit's own controller, for models whose
	 * stream geometry another model shares: the Red 4Pre and 8Pre
	 * (Thunderbolt 2) report the same pair as the Red 8Line and 16Line
	 * (Thunderbolt 3). 0 = not needed (the geometry alone identifies the
	 * model). See clarett_unit_tb_gen().
	 */
	u8 tb_gen;
	/*
	 * The device's MODEL_ID answer {family, model}, which identifies the
	 * model outright (clarett_detect_model()). 0 = not yet read from a
	 * unit: such a model is matched by stream geometry (and tb_gen), but
	 * only for a unit whose answer no other entry claims.
	 */
	u8 id_family;
	u8 id_model;
	/*
	 * Hardware-meter source selector (8PreX only; others have one or no
	 * source).
	 */
	const struct clarett_meter_source *meter_sources;
	int n_meter_sources;

	/*
	 * The stream geometry this model reports (STREAM_INFO band 0). Used
	 * only to identify the model and to cross-check a MODEL_ID match: the
	 * stream itself is sized from the device's answer (clarett.capture_ch,
	 * clarett.playback_ch).
	 */
	u8 capture_channels;			/* block-1 RX stream width */
	u8 playback_channels;			/* block-0 TX stream width */
	/*
	 * ADAT S/MUX: the frame stays capture_channels wide at every rate, but
	 * the device stops writing the ADAT channels S/MUX removes (8 -> 4 -> 2
	 * per port), and the driver blanks them (clarett_set_rx_live()). These
	 * are the leading capture channels still written at double and quad
	 * speed; the rest is a contiguous tail. 0 = all channels live. The
	 * device reports the same counts (STREAM_INFO bands 1 and 2), and the
	 * driver uses its answer: this table is only a cross-check, and a
	 * disagreement is logged. A nonzero value also says the model is known
	 * to run at that speed, so a band the device then does not answer is
	 * worth a warning.
	 */
	u8 rx_live_mid;		/* capture channels written at 88.2/96 kHz */
	u8 rx_live_high;	/* capture channels written at 176.4/192 kHz */
	/*
	 * Move the capture stream's loopback pair to the end of each frame.
	 * The device puts loopback after the fixed inputs and before ADAT, so
	 * the channels S/MUX removes stay a tail of the frame; the Clarett
	 * router names the pair last (PCM 19-20 on a 4Pre), so
	 * clarett_rx_drain() moves it and shifts the channels after it down
	 * two, which makes ALSA capture channel n the router's PCM n. The Red
	 * maps name capture in stream order, so the Reds leave it alone. Where
	 * the pair is comes from the device (clarett.rx_loopback_at).
	 */
	bool loopback_last;
	/*
	 * The pair's device channel as measured on this model: a cross-check
	 * on the device's answer, and the fallback if it gives none.
	 */
	u8 rx_loopback_at;
	/* selectable clock sources, Internal first */
	const struct clarett_clock_src *clock_srcs;
	u8 n_clock_srcs;
};

/*
 * GET-response DMA layout. The device DMAs the response into resp_buf as a
 * 16-byte FCP header followed by the requested bytes:
 *   resp[0..3]  = echoed cmd (CMD_EXEC_FLAG | opcode) — guard on this
 *   resp[4..5]  = size: # of payload bytes the device actually returned
 *   resp[6..7]  = echoed request seq
 *   resp[8..11] = FCP error word: 0 = OK; 0x3 = the device refusing the session
 *   resp[16+i]  = config[offset + i]  for a GET_DATA{offset, len}
 * The header is zeroed before each command, so an echo of 0 means nothing
 * landed. The echo alone is not sufficient: a refused command can land a header
 * with size=0 and no payload, so a reader must ALSO require size > 0 before
 * consuming resp[16+].
 */
#define FCP_RESP_ECHO_OFF        0
#define FCP_RESP_SIZE_OFF        4
/* echoed request seq in the DMAed response header */
#define FCP_RESP_SEQ_OFF         6
/* FCP error word; see layout comment above */
#define FCP_RESP_STATUS_OFF      8
#define FCP_RESP_DATA_OFF        16
/*
 * Status words seen on a working session, one per validation stage: 0 valid; 1
 * bad parameter (offset out of range, oversized length); 4 unsupported category
 * (e.g. 0x009, ESP_DFU); 7 unknown opcode, or an unknown sub-op inside a
 * supported category. Zero-length and past-the-end reads are accepted (0). A
 * refused session answers everything alike: status 3, size 0, seq 0 (not
 * echoed), opcode echoed.
 */
#define FCP_RESP_ERR_OK          0x00

/*
 * Deadline for a command to be accepted, and again for its response DMA to
 * land. A response that misses it is retired by the next command
 * (clarett_retire_lost()).
 */
#define CLARETT_RESP_TIMEOUT_MS  100
/*
 * Response deadline for the FLASH category (0x004xxx): a flash read can take
 * far longer than any other command, and has outlasted the normal 100 ms.
 */
#define CLARETT_FLASH_TIMEOUT_MS 2000
/* clarett_set_data single-write cap (small configs) */
#define CLARETT_MAX_PAYLOAD      64
/*
 * Mailbox payload limit, request and reply alike: the fw-info word at 0x8010
 * reads 0x400. A GET_DATA asking for 1025 bytes comes back with 1024; from
 * 1032 bytes up the device refuses it. The vendor driver splits bulk writes
 * at 1024 (an 8-byte SET_DATA header + 1016 bytes) and reads in 1016-byte
 * chunks. SET_MUX, the largest the driver itself sends, is 412.
 */
#define CLARETT_MBOX_DATA_MAX    1024
/* shadow of the device config/app space */
#define CLARETT_CONFIG_SIZE      256

/*
 * A hardware-meter source option: its device value and the three per-band
 * channel-index tables the host writes (@136/146/156) when selecting it,
 * alongside SET_DATA{184}=value + DATA_CMD{8}. The selector control is
 * fcp-server's; clarett_meter_source_follow() writes the tables.
 */
struct clarett_meter_source {
	const char *name;
	u8 value;      /* Analogue=1 / S/PDIF=2 / ADAT1=4 / ADAT2=8 */
	u8 tbl[3][10]; /* meters-l, meters-m, meters-h (per sample-rate band) */
};

/* meter level range 0..4095 (matches scarlett2) */
#define CLARETT_METER_MAX        4095
/*
 * Most channels one Level Meter control can expose: an INTEGER control's value
 * array.
 */
#define CLARETT_METER_MAX_CHANNELS				\
	((int)ARRAY_SIZE(((struct snd_ctl_elem_value *)NULL)	\
			 ->value.integer.value))
/*
 * A map wider than that is split across several "Level Meter" controls that
 * share the name and differ in ALSA index (0, 1, ...), each covering the next
 * CLARETT_METER_MAX_CHANNELS channels with its own slice of the labels. A
 * client that only knows the first control still reads the first 128 channels
 * correctly. Two parts cover the 255 slots the meter map can address.
 */
#define CLARETT_METER_PARTS	2
/* 255 */
#define CLARETT_METER_MAX_MAP	\
	(CLARETT_METER_PARTS * CLARETT_METER_MAX_CHANNELS - 1)

struct clarett;

/* request_irq dev_id: identifies the card and which MSI vector fired */
struct clarett_irqctx {
	struct clarett *c;
	unsigned int idx;
};

/*
 * What the interrupt sweep sees of a stream's period events (under irq_lock).
 * The servicer copies it into its telemetry window (clarett_svc_collect()).
 */
struct clarett_irq_stats {
	/* when the last period event was collected */
	ktime_t last_ev;
	/*
	 * Per window: the longest gap between events and the events later
	 * than clarett_tick_late_us(); the largest counter step (a doubled
	 * step is a missed event); the longest sweep (a stall inside a
	 * readl() shows here).
	 */
	u64 gap_max_us, sweep_us_max;
	u32 gap_late, step_max;
	/* per stream, cumulative */
	u32 wraps, bad_reads, bad_or, overruns, underruns, rx_faults, cause_or;
	bool seen, cause_told;
};

/*
 * Servicer telemetry: the 2-second window and the run-wide summary, kept by
 * the IRQ thread (clarett_engine.c). The event figures are the interrupt
 * sweep's (struct clarett_irq_stats), copied in at each window.
 */
struct clarett_svc_stats {
	u32 wraps;
	u32 bad_reads;
	/* cumulative OR of every unusable 0x100/0x300 sample (badbits) */
	u32 bad_or;
	/*
	 * Cumulative OR of every 0x100 summary read (IRQ0_CAUSE_KNOWN says
	 * which bits are understood).
	 */
	u32 cause_or;
	/* events flagged CLARETT_CTR_OVERRUN (device saw a missed ack) */
	u32 overruns;
	/*
	 * 0x100 reads showing IRQ0_CAUSE_TX_UNDERRUN (the playback engine ran
	 * dry). A count of samples, not of separate events.
	 */
	u32 underruns;
	/*
	 * 0x100 reads showing IRQ0_CAUSE_RX_FAULT (the capture engine failed).
	 * Also a count of samples.
	 */
	u32 rx_faults;
	/* backstop sweeps that found an event the interrupt had not reported */
	u32 backstops;
	/*
	 * Previous window's values of the cumulative counters, so a window can
	 * tell whether IT was bad.
	 */
	u32 prev_bad_reads, prev_overruns, prev_underruns, prev_rx_faults;
	u32 prev_backstops;
	/*
	 * Run-wide worst case, for the one-line summary at stop (the windows
	 * reset their own maxima).
	 */
	u64 run_gap_max_us, run_read_us_max;
	u32 run_late, run_step_max;
	/* when the stream was released (stream_run set) */
	ktime_t run_start;
	/*
	 * Event lateness. The period counters cannot show it: they accumulate
	 * the hardware counter delta, so a late event is made up on the next
	 * one and the totals stay smooth while the audio glitches. What
	 * matters is the wall-clock gap between events, against a nominal that
	 * follows the period and the rate (clarett_tick_late_us(); do not
	 * reintroduce a fixed threshold). step_max is the same signal without a
	 * clock: a doubled step is a missed event.
	 */
	u64 gap_max_us;
	u32 gap_late, step_max;
	/*
	 * readmax = the longest interrupt sweep (us). If it is close to
	 * gapmax, the stall was inside a readl() (the link or the whole host
	 * stalled).
	 */
	u64 read_us_max;
};

/* --- per-card state ----------------------------------------------------- */
struct clarett {
	struct pci_dev *pci;
	struct snd_card *card;
	/* this card's index[]/id[]/enable[] entry (clarett_get_slot()) */
	int card_slot;
	void __iomem *bar0;
	/* selected at probe; see struct clarett_model */
	const struct clarett_model *model;
	/*
	 * The device's stream geometry (STREAM_INFO band 0), which sizes the
	 * rings, the descriptors, the engine's arm registers and the PCM,
	 * whatever the model table says.
	 */
	u8 playback_ch;
	u8 capture_ch;
	/* the device's MODEL_ID answer, if it gave one (id_ok) */
	u32 id_family;
	u32 id_model;
	bool id_ok;

	/* serialises FCP transactions */
	struct mutex mbox_lock;
	u16 seq;
	/* response deadline override while probe asks; 0 = none */
	unsigned int resp_deadline_ms;

	void *resp_buf;			/* coherent GET-response DMA buffer */
	dma_addr_t resp_dma;
	size_t resp_size;

	/*
	 * The unit's serial, from flash, read on the first read of the PCI
	 * device's "serial" sysfs attribute and cached (clarett_read_serial);
	 * deliberately never logged. serial_state: 0 = not yet read, 1 = read,
	 * -1 = the read failed (not retried).
	 */
	char serial[CLARETT_SERIAL_LEN];
	int serial_state;
	/* one flash read at a time; guards serial and serial_state */
	struct mutex serial_lock;

	/*
	 * MSI / async notifications (vec0). The ISR IS the mailbox completion
	 * path: while cmd_inflight it clears 0x100, then completes
	 * mbox_accepted/mbox_landed on the 0x400 phase bits. Set at probe
	 * (required) and cleared when the IRQs are freed; the mailbox refuses
	 * commands while it is clear.
	 */
	bool irq_ready;
	/* controls registered; notify path may snd_ctl_notify */
	bool ctl_ready;
	/*
	 * Set once by clarett_hw_teardown(): the BAR mapping, the response
	 * buffer and the stream rings (devres-managed) are freed when remove()
	 * returns, while userspace may still hold the card. Every register
	 * access, mailbox command, meter read and TX-ring write checks it.
	 * Written under pcm_lock, mbox_lock and hwdep_lock in turn.
	 */
	bool hw_gone;
	/* MSI vectors actually allocated (<= CLARETT_NUM_VECTORS) */
	int n_vec;
	struct clarett_irqctx irq_ctx[CLARETT_NUM_VECTORS];
	struct work_struct notify_work;
	/* debounced DATA_CMD{PERSIST}; see CLARETT_SAVE_DELAY_MS */
	struct delayed_work save_work;
	atomic_t notify_bits;
	/* by the vec0 ISR on 0x400 bit0 (request accepted), in flight */
	struct completion mbox_accepted;
	/* ...on 0x400 bit1 (response landed), in flight */
	struct completion mbox_landed;
	/*
	 * Response-address acknowledgement (0x400 bit0 after the 0x414 write);
	 * see CLARETT_ADDR_ACK_MS.
	 */
	struct completion addr_acked;
	bool addr_ack_wait;	/* the ISR completes addr_acked on 0x400 bit0 */
	/*
	 * 0x400 command-phase bits (NOTIFY_PHASE_MASK) the interrupt sweep read
	 * while the current command was in flight. The sweep is the only
	 * reader of 0x400, since it is read-to-clear; this is where the mailbox
	 * learns what it saw.
	 */
	atomic_t mbox_phase;
	/*
	 * Set when the last command produced no response at all, or one
	 * echoing another sequence number: the device is still answering an
	 * earlier, unretired command. Probe reads it to report a device that
	 * never became ready.
	 */
	bool mbox_wedged;
	/*
	 * A command the device accepted but whose response missed its deadline.
	 * The device holds every later command until that response is
	 * acknowledged, so the next command first waits for it to land and acks
	 * it (clarett_retire_lost()).
	 */
	bool lost_pending;
	u32 lost_echo;	/* CMD_EXEC_FLAG | opcode of the lost command */
	u16 lost_seq;
	/*
	 * Set while a mailbox command is in flight (submit to complete): the
	 * ISR then reads 0x100 first and records the 0x400 phase bits for the
	 * command (clarett_irq_event()), and the servicer leaves 0x100/0x500
	 * alone.
	 */
	atomic_t cmd_inflight;

	/* the knob follow, run on an event (clarett_schedule_follow) */
	struct delayed_work follow_work;
	/* system resume: re-attach after the host is awake */
	struct delayed_work resume_work;
	/*
	 * reset a stream engine that raised no period (clarett_recover_work);
	 * recover_at = jiffies of the last one requested, 0 = never
	 */
	struct work_struct recover_work;
	unsigned long recover_at;

	/*
	 * FCP hwdep level meter. fcp-server creates the "Level Meter"
	 * control(s) via FCP_IOCTL_SET_METER_MAP: hwdep_meter_map[i] indexes
	 * the device's raw meter array (or -1 = no source) for output channel
	 * i; hwdep_meter_levels is the GET_METER scratch buffer
	 * (hwdep_n_meter_slots u32s). hwdep_meter_labels_tlv[p] carries part
	 * p's channel-name TLV, set by FCP_IOCTL_SET_METER_LABELS. Freed with
	 * the card (clarett_hwdep_free_meters()). Mirrors sound/usb/fcp.c.
	 */
	/* serialises the hwdep meter ioctls vs the control callbacks */
	struct mutex hwdep_lock;
	/*
	 * hwdep notification relay. A device notification (0x400 cause,
	 * detected in clarett_irq -> clarett_notify_work) sets
	 * hwdep_notify_event and wakes any fcp-server blocked in read()/poll().
	 * Lock-free: atomic_or to accumulate, atomic_xchg to drain.
	 */
	wait_queue_head_t hwdep_notify_wait;
	atomic_t hwdep_notify_event;
	/* coalesces relay wakes, at most one per CLARETT_NOTIFY_MS */
	struct delayed_work hwdep_notify_dwork;
	/* dwork INIT'd: gates cancel (probe-error paths never got here) */
	bool hwdep_ready;
	/*
	 * One "Level Meter" control per CLARETT_METER_MAX_CHANNELS channels,
	 * ALSA index = part.
	 */
	struct snd_kcontrol *hwdep_meter_ctl[CLARETT_METER_PARTS];
	/* controls created: DIV_ROUND_UP(channels, per-part max) */
	int hwdep_meter_parts;
	s16 *hwdep_meter_map;
	/*
	 * GET_METER scratch + cache (rate-limited; see clarett_hwdep_meter_get)
	 */
	__le32 *hwdep_meter_levels;
	/* jiffies of the last GET_METER; 0 = never */
	unsigned long hwdep_meter_polled;
	/* map_size: channels across all parts */
	int hwdep_meter_channels;
	/* device raw meter count */
	int hwdep_n_meter_slots;
	/* each part's own labels */
	unsigned int *hwdep_meter_labels_tlv[CLARETT_METER_PARTS];
	unsigned int hwdep_meter_labels_tlv_size[CLARETT_METER_PARTS];

	/* Data-plane engine state (the PCM path). */
	bool stream_on;
	/*
	 * RX descriptor fragment SLOT stride in bytes (>= audio
	 * bytes/fragment): a power of two, so no fragment straddles a page
	 */
	u32 rx_slot;
	/*
	 * TX descriptor fragment SLOT stride, mirror of rx_slot: a straddling
	 * TX fragment is mis-framed by the device
	 */
	u32 tx_slot;
	/*
	 * sample rate last programmed with SET_CLOCK, published at
	 * /proc/asound/cardN/clarett for fcp-server's per-rate meter layout.
	 * Seeded at probe from the device.
	 */
	u32 cur_rate;
	/*
	 * the "Clock Source" control's value, the source SET_CLOCK carries
	 * (CLARETT_CLOCK_*); Internal at probe, until alsactl restores the
	 * saved state
	 */
	int clock_src;
	/*
	 * the "Clock Source" items: the device's CLOCK_LIST, named from
	 * PORT_NAME, or the model's table if the device gave none
	 * (clarett_read_clock_srcs)
	 */
	struct clarett_clock_src clock_srcs[CLARETT_MAX_CLOCK_SRCS];
	char clock_names[CLARETT_MAX_CLOCK_SRCS][CLARETT_CLOCK_NAME_LEN];
	u8 n_clock_srcs;
	/*
	 * capture channels the device writes at single/double/quad
	 * speed: STREAM_INFO's answer, read at probe
	 * (clarett_read_rx_live); valid for the first speed_bands
	 */
	u8 rx_live[CLARETT_SPEED_BANDS];
	/*
	 * converter latency in frames per speed band, playback (DAC) and
	 * capture (ADC): STREAM_INFO's a and b, read at probe; 0 = none
	 * reported. Added to each direction's runtime delay.
	 */
	u16 lat_play[CLARETT_SPEED_BANDS];
	u16 lat_cap[CLARETT_SPEED_BANDS];
	/*
	 * speed bands the device answered STREAM_INFO for (1 = single
	 * speed only, 3 = up to 192 kHz): the rates the PCM offers
	 */
	u8 speed_bands;
	/*
	 * device capture channel of the first loopback channel, which
	 * clarett_rx_drain() moves to the end of each frame; 0 = leave the
	 * stream order alone (clarett_read_rx_layout)
	 */
	u8 rx_loopback_at;
	/*
	 * the unit has DIN MIDI: MIDI_INFO's answer, else the model's has_midi
	 * (clarett_read_midi_ports)
	 */
	bool has_midi;
	/*
	 * leading bytes of each capture frame the device fills at the
	 * negotiated rate, and the S/MUX-removed tail after them, which the
	 * drain blanks. Latched at prepare from rx_live[]. 0 dead = full width.
	 */
	u32 rx_live_bytes;
	u32 rx_dead_bytes;
	/*
	 * effective RX IRQ cadence (descriptors between markers); 0 = default
	 * 16. Prepare derives it from the negotiated ALSA period
	 * (clarett_irq_descs).
	 */
	u32 irq_descs;
	/*
	 * period (frames) both directions share this session (0 = none). The
	 * first configured direction pins it; the other is constrained to
	 * match.
	 */
	u32 lock_period;
	/*
	 * sample rate each direction (SNDRV_PCM_STREAM_*) is configured at; 0 =
	 * not configured. The engine runs at one rate, so the other direction
	 * is constrained to match (clarett_rule_lock_rate).
	 */
	u32 lock_rate[2];
	/* coherent streaming ring buffer */
	void *stream_buf;
	dma_addr_t stream_dma;
	size_t stream_size;
	/*
	 * The backstop: armed per stream, runs a full sweep when no period
	 * event arrived since its last expiry (clarett_svc_backstop()).
	 */
	struct hrtimer svc_timer;
	/* stream_periods at the backstop's last expiry */
	int svc_bs_periods;
	/* backstop sweeps that collected an event (telemetry) */
	atomic_t svc_backstops;
	/* the backstop has warned about an all-ones read this stream */
	bool svc_bs_warned;
	/* when the IRQ thread next logs a telemetry window (jiffies) */
	unsigned long svc_next_log;
	/* the IRQ thread's telemetry (window and run-wide summary) */
	struct clarett_svc_stats svc_st;
	/* set by the sweep with a period event: the IRQ thread has work */
	atomic_t svc_wake;
	/* period events collected this stream (the sweep counts them) */
	atomic_t stream_periods;
	/*
	 * The 0x300 counter pcm_frames counts to: set with it by the tick,
	 * under pcm_lock, so a live position is placed against the same event
	 * the frame clock reached.
	 */
	u32 stream_ctr;
	/*
	 * Serialises the cause sweep (clarett_irq_sweep()), which runs from
	 * the MSI handler and from the backstop timer. The fields below it are
	 * the sweep's.
	 */
	spinlock_t irq_lock;
	/* the 0x300 counter as last read, and its last positive step */
	u32 irq_ctr;
	u32 stream_ctr_step;
	/* counter units collected and not yet taken by the servicer */
	u32 irq_pending;
	struct clarett_irq_stats irq_st;
	/* the sweep acks 0x300 only while set (from arm to engine stop) */
	bool stream_run;

	/*
	 * PCM. The servicer advances pcm_frames per 0x300 tick and reports
	 * periods (clarett_pcm_tick). Capture is ring block 1 (0x300).
	 */
	struct snd_pcm *pcm;
	/* live capture substream (NULL when idle) */
	struct snd_pcm_substream *pcm_sub;
	/* live playback substream (NULL when idle) */
	struct snd_pcm_substream *pcm_play_sub;
	/*
	 * The hardware rings live in ONE contiguous coherent buffer
	 * (c->stream_buf); split allocations do not clock. Block 0 (TX, silent
	 * with no playback attached) first, block 1 (capture) second. Samples
	 * are copied between the rings and the ALSA buffers each period.
	 */
	/* guards the tick's ring<->ALSA copies vs hw_free teardown */
	struct mutex pcm_lock;
	/* capture trigger START..STOP: gate period delivery */
	bool pcm_running;
	/* playback trigger START..STOP: gate period delivery */
	bool play_running;
	/* STOP: the next fill silences the TX ring (close may be late) */
	bool tx_silence;
	/*
	 * Playback fill marks on the engine frame clock (clarett_play_fill(),
	 * under pcm_lock): the TX ring holds this stream's data up to
	 * tx_data_to and silence from there to tx_silence_to. Reset at START.
	 */
	u64 tx_data_to;
	u64 tx_silence_to;
	/* START: cleared; the first fill checks the anchor is still ahead */
	bool play_primed;
	/* engine frame clock since arm (shared by both directions) */
	u64 pcm_frames;
	/*
	 * Where the playback engine has read to, on the same clock: pcm_frames
	 * plus the ring position's lead over the last event, read whenever
	 * .pointer or the fill needs it; only moves forward; may lag pcm_frames
	 * while no playback runs (users take the larger). Under pcm_lock.
	 */
	u64 play_live;
	/*
	 * Capture: how far the RX ring has been copied into the ALSA buffer,
	 * on the same clock. Every period event copies up to the event, and
	 * .pointer copies up to the engine's live position, so this runs ahead
	 * of pcm_frames by up to a period. Under pcm_lock.
	 */
	u64 cap_drained;
	/*
	 * Where each direction joined that shared clock (its frame 0): ALSA
	 * zeroes hw_ptr at every prepare, so .pointer reports relative to it.
	 * base % ring is also the rotation between ALSA buffer and hardware
	 * ring offsets in the copies.
	 */
	/*
	 * capture: set at prepare, moved at START to the next event, the same
	 * frame as play_base, so a linked duplex has no offset between them
	 */
	u64 pcm_base;
	/*
	 * playback: the engine frame where ALSA frame 0 plays. Set at
	 * prepare, moved at START one period ahead (it may lie ahead of
	 * pcm_frames; .pointer holds 0 until the engine gets there).
	 */
	u64 play_base;
	/* last capture period index reported via period_elapsed */
	u64 pcm_last_period;
	/* last playback period index reported via period_elapsed */
	u64 play_last_period;

	/*
	 * DIN MIDI (rawmidi over the REG_MIDI_DATA register UART). RX is
	 * drained from the interrupt sweep (clarett_midi_irq) and pushed to
	 * midi_in when the input is triggered; TX is written from midi_out into
	 * REG_MIDI_DATA by the output trigger and, while the FIFO is full, from
	 * the transmit-ready interrupt. The *_up flags are the rawmidi trigger
	 * gates. rmidi is set LAST at create and doubles as the ISR's "MIDI
	 * live" guard.
	 */
	struct snd_rawmidi *rmidi;
	/* RX substream (set at input open) */
	struct snd_rawmidi_substream *midi_in;
	/* TX substream (set at output open) */
	struct snd_rawmidi_substream *midi_out;
	/* input trigger gate: push RX bytes to ALSA */
	bool midi_in_up;
	/* output trigger gate: TX may write */
	bool midi_out_up;
	/*
	 * From system suspend until the resume re-attach has finished, RX is
	 * drained but not delivered: after a sleep the unit's RX FIFO hands
	 * back a burst of stale bytes.
	 */
	bool midi_rx_discard;
	/*
	 * TX state, under midi_tx_lock (taken from the output trigger and, IRQs
	 * off, from the interrupt sweep): whether MIDI_TX_IRQ_EN is set, and
	 * whether TX is parked for system sleep.
	 */
	spinlock_t midi_tx_lock;
	bool midi_tx_irq;
	bool midi_tx_parked;
	/*
	 * Serialises the RX FIFO drain, which runs for every MSI vector, on
	 * whichever CPU each fires: two drainers would reorder the bytes. Taken
	 * in hardirq context and, with IRQs off, by clarett_midi_resume().
	 */
	spinlock_t midi_rx_lock;

	/*
	 * Write-through shadow of the config space, seeded from the device at
	 * probe, so the probe-time enable-bit writes can read-modify-write
	 * correctly.
	 */
	u8 shadow[CLARETT_CONFIG_SIZE];
	/*
	 * Per-byte "the shadow is known to match hardware" flags. A shadow byte
	 * is only authoritative once we've written it (write-through) or seeded
	 * it from the device. A skip-if-unchanged optimisation is sound ONLY
	 * for known bytes: for bytes the device does not report back (preamp
	 * Mode@166/Air@174) the shadow stays 0, and skipping "set to 0" would
	 * silently drop a real change.
	 */
	DECLARE_BITMAP(shadow_known, CLARETT_CONFIG_SIZE);
};

static inline void clarett_put_le32(u8 *p, u32 v)
{
	p[0] = v;
	p[1] = v >> 8;
	p[2] = v >> 16;
	p[3] = v >> 24;
}

static inline u32 clarett_get_le32(const u8 *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (u32)p[3] << 24;
}

static inline u16 clarett_get_le16(const u8 *p)
{
	return p[0] | p[1] << 8;
}

static inline void clarett_put_le16(u8 *p, u16 v)
{
	p[0] = v;
	p[1] = v >> 8;
}

/*
 * Hardware IRQ period in bytes for a stream of `channels` (the 0x208/0x308 SIZE
 * register value): one period is 4 interleaved S32_LE frames (8PreX 28ch ->
 * 0x1c0, 2Pre TX 4ch -> 0x40 / RX 14ch -> 0xe0, Red 8Line 64ch -> 0x400). This
 * is the IRQ granularity, decoupled from the descriptor fragment (4 periods per
 * 8PreX fragment).
 */
static inline u32 clarett_period_bytes(u8 channels)
{
	return (u32)channels * 4 * 4;
}

/*
 * PCM descriptor-table geometry (per-direction). Every entry is a bare 8-byte
 * LE bus address; the fragment is exactly CLARETT_FRAG_FRAMES interleaved
 * frames = channels*4*16 bytes, with no alignment rounding (2Pre TX 4ch->0x100,
 * RX 14ch->0x380, 8PreX 28ch->0x700). The RX ring carries a periodic IRQ flag
 * (bit1) every clarett_irq_descs() descriptors — THIS is what raises the
 * counted 0x300 period; a ring flagged only at the end never advances the
 * counter. The LAST entry adds the wrap flag (bit0): TX 0x01, RX 0x03
 * (wrap|IRQ). No zero terminator.
 */
/* pad the table so the sample area starts 0x100-aligned (harmless) */
#define CLARETT_DESC_ALIGN	0x100
/* last-entry flag, block 0 (TX): bit0 = end-of-list/wrap */
#define CLARETT_DESC_WRAP_TX	0x01
/* last-entry flag, block 1 (RX): bit0 wrap | bit1 IRQ */
#define CLARETT_DESC_WRAP_RX	0x03
/* periodic per-period IRQ marker on RX descriptors (bit1) */
#define CLARETT_DESC_IRQ	0x02

/*
 * A descriptor covers exactly CLARETT_FRAG_FRAMES frames. CLARETT_IRQ_DESCS is
 * the default number of descriptors the RX engine consumes between period IRQs:
 * 16 = 256 frames = 5.33 ms at 48k. The count is the host's choice, as long as
 * RX descriptors carry the flag at that cadence.
 */
#define CLARETT_FRAG_FRAMES	16
#define CLARETT_IRQ_DESCS	16

static inline u32 clarett_frag_bytes(u8 channels)
{
	return (u32)channels * 4 * CLARETT_FRAG_FRAMES;
}

/*
 * The playback engine reads at most CLARETT_TX_FRAG_MAX_BYTES per descriptor,
 * then moves to the next one, so a wide TX stream (the Red's 64 channels make
 * 0x1000 at 16 frames) halves its fragment until it fits. Every Clarett keeps
 * 16 frames. Capture is not capped: the Red's 0xf00 RX fragment is read whole.
 */
#define CLARETT_TX_FRAG_MAX_BYTES	0x800

static inline u32 clarett_tx_frag_frames(u8 channels)
{
	u32 frames = CLARETT_FRAG_FRAMES;

	while (frames > 1 &&
	       (u32)channels * 4 * frames > CLARETT_TX_FRAG_MAX_BYTES)
		frames /= 2;
	return frames;
}

static inline u32 clarett_tx_frag_bytes(u8 channels)
{
	return (u32)channels * 4 * clarett_tx_frag_frames(channels);
}

/*
 * Effective RX IRQ cadence (descriptors between periodic IRQ markers).
 * CLARETT_IRQ_DESCS (16) is the default; prepare (clarett_pcm.c) overrides
 * c->irq_descs per-stream from the negotiated ALSA period so a DAW can pick a
 * smaller buffer. A zero field reads as the default, so it is safe before probe
 * sets it. Must divide CLARETT_STREAM_NDESC so the markers (and the wrap on the
 * last entry) place evenly.
 */
static inline u32 clarett_irq_descs(const struct clarett *c)
{
	return c->irq_descs ? c->irq_descs : CLARETT_IRQ_DESCS;
}

/*
 * Frames advanced per 0x300 period IRQ (one IRQ-flagged descriptor consumed =
 * irq_descs frags). Used only as the ALSA period granularity; the actual
 * capture advance is ctr-delta driven (below).
 */
static inline u32 clarett_irq_period_frames(const struct clarett *c)
{
	return clarett_irq_descs(c) * CLARETT_FRAG_FRAMES;
}

/*
 * Frames per 0x300 counter unit: one unit == 16 frames (one descriptor
 * fragment). The capture path advances by (measured ctr delta) * this,
 * self-calibrating to the real hardware period regardless of the per-model step
 * or the IRQ-marker spacing.
 */
#define CLARETT_CTR_FRAMES	16
/*
 * The stream is serviced from vec0's IRQ thread, woken by each period event the
 * interrupt sweep collects. A backstop timer expires every BACKSTOP_PERIODS
 * nominal periods (at least BACKSTOP_MIN_US) and, if no event arrived since its
 * last expiry, runs the sweep itself, reading 0x300 unflagged. Every period
 * event raises an MSI on vec0, so the backstop only covers one that was lost or
 * delayed; a late read costs nothing, since the counter's modular delta
 * recovers the advance it missed.
 *
 * Playback needs no cadence of its own: .ack copies what the app writes at
 * once. A client holding a lead of a few frames depends on that. With a 1 ms
 * refill instead (an earlier build), a Red 8Line with a 48-frame lead at a
 * 32-frame period delivered 160 frames of a 480000-frame ramp: intact, but
 * almost entirely replaced by silence.
 */
#define CLARETT_SVC_BACKSTOP_PERIODS	3
#define CLARETT_SVC_BACKSTOP_MIN_US	1000
/*
 * Modulus of the 0x300 period counter: it wraps at 0x100. Knowing it is what
 * lets a wrap and a LATE POLL be the same arithmetic — a modular difference
 * — so the frames a delayed tick has to make up are recovered instead of
 * discarded (see clarett_stream_service). Recovery is exact for gaps up to a
 * full modulus (16 periods, ~85 ms); beyond that the advance genuinely aliases.
 */
#define CLARETT_CTR_MOD		0x100
/*
 * Layout of the 0x300 cause word.
 *
 * BIT30 == PERIOD OVERRUN: the device sets it on an event raised while the
 * PREVIOUS period had not yet been acknowledged (the host sees two periods
 * merged). The counter in such a sample is valid, so it is consumed, not
 * dropped; masking with ~CLARETT_CTR_KNOWN still rejects a dead link's
 * all-ones reads.
 *
 * A 64-frame period (cadence 4) is the lowest that runs with no coalescing and
 * no overruns; 16 frames (cadence 1), the hardware floor, raises overruns.
 */
/* bit31: a period event is pending */
#define CLARETT_CTR_EVENT	0x80000000u
/* bit30: raised before the previous period was acked */
#define CLARETT_CTR_OVERRUN	0x40000000u
/* the counter itself */
#define CLARETT_CTR_MASK	(CLARETT_CTR_MOD - 1)
#define CLARETT_CTR_KNOWN	\
	(CLARETT_CTR_EVENT | CLARETT_CTR_OVERRUN | CLARETT_CTR_MASK)
/*
 * A period-event gap over clarett_tick_late_us() counts as a LATE tick in the
 * servicer's telemetry.
 *
 * It scales with the period and the rate (the live counter step and cur_rate),
 * since the nominal period spans 0.33 ms to tens of ms. The multiplier is
 * deliberately LOW, so a ~40 ms stall still registers at a 21 ms period; 3/2
 * clears normal jitter by a wide margin. The floor keeps sub-millisecond
 * cadences from tripping on ordinary jitter.
 */
#define CLARETT_TICK_LATE_NUM		3
#define CLARETT_TICK_LATE_DEN		2
#define CLARETT_TICK_LATE_FLOOR_US	2000
/* The spacing of period events (us), from the measured counter step. */
static inline u64 clarett_nominal_period_us(const struct clarett *c)
{
	/*
	 * Both fall back to a 48 kHz, step-0xd default, so it stays sane before
	 * the first counter delta has been measured. cur_rate is seeded at
	 * probe from FCP_SYNC_RATE_CFG and re-published at each stream
	 * handshake, so it is live here.
	 */
	u32 rate = READ_ONCE(c->cur_rate) ?
		   READ_ONCE(c->cur_rate) : CLARETT_DEFAULT_RATE;
	u32 step = c->stream_ctr_step ? c->stream_ctr_step : 0xd;

	return div_u64((u64)step * CLARETT_CTR_FRAMES * USEC_PER_SEC, rate);
}

static inline u64 clarett_tick_late_us(const struct clarett *c)
{
	u64 nominal = clarett_nominal_period_us(c);

	return max_t(u64,
		     nominal * CLARETT_TICK_LATE_NUM / CLARETT_TICK_LATE_DEN,
		     CLARETT_TICK_LATE_FLOOR_US);
}

/*
 * PCM descriptor table size: NDESC bare 8-byte entries, padded to keep the
 * following sample area 0x100-aligned. No +1 terminator slot — the wrap flag
 * on the last entry is the terminator.
 */
static inline size_t clarett_pcm_tbl_bytes(void)
{
	return ALIGN((size_t)CLARETT_STREAM_NDESC * sizeof(__le64),
		     CLARETT_DESC_ALIGN);
}

/*
 * TX, like RX, has two byte sizes once the fragments are slot-padded
 * (c->tx_slot > audio bytes):
 *   _samples = LOGICAL audio (contiguous frames) — the ALSA playback
 *              buffer and the per-period frame math.
 *   _dev     = DEVICE sample area = NDESC slots of c->tx_slot each — what
 *              is allocated and what the descriptors stride over (gaps
 *              between fragments when padded). Equal when unpadded.
 */
static inline size_t clarett_pcm_tx_samples(const struct clarett *c)
{
	return (size_t)CLARETT_STREAM_NDESC *
	       clarett_tx_frag_bytes(c->playback_ch);
}

static inline size_t clarett_pcm_tx_dev_bytes(const struct clarett *c)
{
	return (size_t)CLARETT_STREAM_NDESC * c->tx_slot;
}

/*
 * RX has TWO byte sizes once the fragments are slot-padded (c->rx_slot > audio
 * bytes):
 *   _samples = the LOGICAL audio (contiguous frames) — the ALSA buffer
 *              and the per-period frame math.
 *   _dev     = the DEVICE sample area = NDESC slots of c->rx_slot each —
 *              what is allocated and what the descriptors stride over (with
 *              gaps between fragments when padded). Equal when unpadded.
 */
static inline size_t clarett_pcm_rx_samples(const struct clarett *c)
{
	return (size_t)CLARETT_STREAM_NDESC *
	       clarett_frag_bytes(c->capture_ch);
}

static inline size_t clarett_pcm_rx_dev_bytes(const struct clarett *c)
{
	return (size_t)CLARETT_STREAM_NDESC * c->rx_slot;
}

/*
 * One ring per direction = table + samples. The contiguous buffer is [TX
 * ring][RX ring]; r1 = r0 + tx ring.
 */
static inline size_t clarett_pcm_tx_ring(const struct clarett *c)
{
	/* device area (slotted) for allocation */
	return clarett_pcm_tbl_bytes() + clarett_pcm_tx_dev_bytes(c);
}

static inline size_t clarett_pcm_rx_ring(const struct clarett *c)
{
	/* device area (slotted) for allocation */
	return clarett_pcm_tbl_bytes() + clarett_pcm_rx_dev_bytes(c);
}

/*
 * Stream geometry accessors. total = both rings; rx_off = byte offset of the RX
 * SAMPLE area (the engine's capture write target) within the contiguous buffer;
 * rx_area = its size; r1 = the block-1 descriptor table base.
 */
static inline size_t clarett_stream_tx_off(const struct clarett *c)
{
	/* samples sit past the TX descriptor table */
	return clarett_pcm_tbl_bytes();
}

static inline size_t clarett_stream_tx_area_bytes(const struct clarett *c)
{
	return clarett_pcm_tx_samples(c);
}

static inline size_t clarett_stream_rx_off(const struct clarett *c)
{
	/*
	 * Past the TX ring and the RX table, PAGE-ALIGNED so each RX fragment
	 * slot (a power of two, <= PAGE) is page-contained; a fragment
	 * straddling a page drifts the capture channels.
	 */
	return ALIGN(clarett_pcm_tx_ring(c) + clarett_pcm_tbl_bytes(),
		     PAGE_SIZE);
}

static inline size_t clarett_stream_rx_area_bytes(const struct clarett *c)
{
	return clarett_pcm_rx_samples(c);
}

static inline size_t clarett_stream_r1_off(const struct clarett *c)
{
	/* base of block 1: its descriptor table */
	return clarett_pcm_tx_ring(c);
}

static inline size_t clarett_stream_total_bytes(const struct clarett *c)
{
	/* RX samples last; page-aligned */
	return clarett_stream_rx_off(c) + clarett_pcm_rx_dev_bytes(c);
}

/* mailbox.c */
int clarett_fcp(struct clarett *c, u32 opcode, const u8 *data, u16 len);
void clarett_mbox_clear_causes(struct clarett *c);
int clarett_fcp_cmd(struct clarett *c, u32 opcode, const u8 *req, u16 req_len,
		    u8 *resp, u16 resp_len);
int clarett_fcp_read(struct clarett *c, u32 opcode, const u8 *req, u16 req_len,
		     u8 *resp, u16 resp_len, u16 *size, u32 *status);

/* hwdep.c */
/* create the FCP hwdep (fcp-server transport) */
int clarett_hwdep_init(struct clarett *c);
/* relay a device notification to fcp-server */
void clarett_hwdep_notify(struct clarett *c, u32 ev);
/* stop the relay before c is freed (UAF guard) */
void clarett_hwdep_free(struct clarett *c);
/* free the Level Meter buffers, with the card */
void clarett_hwdep_free_meters(struct clarett *c);
int clarett_set_data(struct clarett *c, u32 offset, u32 len, const u8 *val);
int clarett_data_cmd(struct clarett *c, u32 activate);
int clarett_write_u8(struct clarett *c, u32 offset, u8 val, u32 activate);
int clarett_write_u8_nosave(struct clarett *c, u32 offset, u8 val,
			    u32 activate);
/*
 * Schedule the debounced NVRAM commit (DATA_CMD{PERSIST}) so a control change
 * survives a power cycle. Called from the in-kernel write path and from the
 * hwdep relay when fcp-server commits a config change; gated on ctl_ready. See
 * the definition.
 */
void clarett_schedule_persist(struct clarett *c);

/* BAR0 access wrappers. */
void clarett_wl(struct clarett *c, u32 off, u32 val);
u32 clarett_rl(struct clarett *c, u32 off);

int clarett_write_bits(struct clarett *c, u32 offset, u8 mask, u8 val,
		       u32 activate);

/* main.c — the attach sequence, repeated on resume */
void clarett_hw_init(struct clarett *c);
int clarett_seed_shadow(struct clarett *c);
int clarett_enable_monitor_hw_controls(struct clarett *c);

/* models.c */
/* the id_table's placeholder until clarett_detect_model() answers */
extern const struct clarett_model clarett_2pre;
const struct clarett_model *
clarett_detect_model(struct clarett *c, bool *collapsed, bool quiet);
void clarett_log_ident(struct clarett *c);
void clarett_read_rx_live(struct clarett *c);
void clarett_read_clock_srcs(struct clarett *c);
void clarett_read_rx_layout(struct clarett *c);
void clarett_read_midi_ports(struct clarett *c);

/* engine.c — data-plane engine (shared with pcm.c) */
void clarett_engine_arm(struct clarett *c, dma_addr_t r0, dma_addr_t r1);
void clarett_engine_run(struct clarett *c);
/* probe: set up the backstop timer */
void clarett_engine_init(struct clarett *c);
/* vec0's IRQ thread: the stream tick */
irqreturn_t clarett_svc_thread(int irq, void *dev_id);
/* wake vec0's IRQ thread from outside vec0's own handler */
void clarett_svc_kick(struct clarett *c);
void clarett_engine_stop(struct clarett *c);
void clarett_engine_irq_summary(struct clarett *c, u32 sum);
void clarett_engine_irq_period(struct clarett *c, u32 c2);
u32 clarett_irq_sweep(struct clarett *c, bool full);
void clarett_quiesce_dma(struct pci_dev *pci, void __iomem *bar0);

/* follow.c */
void clarett_save_work(struct work_struct *work);
void clarett_notify_work(struct work_struct *work);
void clarett_follow_work(struct work_struct *work);
/*
 * Write the selected meter source's per-band channel tables (@136/146/156) and
 * commit; see the definition. Called from the hwdep CMD path when fcp-server
 * writes the selector byte @184.
 */
void clarett_meter_source_follow(struct clarett *c, u8 source);
void clarett_schedule_follow(struct clarett *c);

/* pm.c */
extern const struct dev_pm_ops clarett_pm;
extern const struct pci_error_handlers clarett_err_handlers;
void clarett_resume_work(struct work_struct *work);
void clarett_recover_work(struct work_struct *work);
bool clarett_request_recover(struct clarett *c);
/* at most one engine-recovery reset per this long */
#define CLARETT_RECOVER_INTERVAL_MS	30000

/* pcm.c */
int clarett_create_pcm(struct clarett *c);
/*
 * The "Clock Source" enum control. Driver-owned rather than fcp-server's,
 * because the source lives only in the SET_CLOCK payload alongside the rate —
 * see the comment on the control in clarett_pcm.c.
 */
int clarett_add_clock_control(struct clarett *c);
void clarett_pcm_tick(struct clarett *c, u32 add_frames, u32 ctr);
/* system sleep: tear the engine down, silence TX */
void clarett_pcm_suspend(struct clarett *c);
/* system sleep: re-send the Clock Source */
void clarett_pcm_resume(struct clarett *c);

/* midi.c */
/* register the DIN MIDI rawmidi (no-op on a unit without MIDI) */
int clarett_create_midi(struct clarett *c);
/* MIDI interrupt: drain RX, refill TX, acknowledge */
void clarett_midi_irq(struct clarett *c);
/* stop TX and its interrupt before teardown (safe if no MIDI) */
void clarett_midi_stop(struct clarett *c);
/* system sleep: park TX and its interrupt, keep the gates */
void clarett_midi_suspend(struct clarett *c);
/* system sleep: restart TX if output is up */
void clarett_midi_resume(struct clarett *c);

#endif /* CLARETT_H */
