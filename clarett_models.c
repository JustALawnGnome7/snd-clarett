// SPDX-License-Identifier: GPL-2.0-only
/*
 * Focusrite Clarett/Red (Thunderbolt) ALSA driver — the families, the model
 * names and identification.
 */
#include <linux/pci.h>
#include <linux/slab.h>
#include "clarett.h"

/* --- families -------------------------------------------------------- */

/*
 * Fallback clock sources for the "Clock Source" control, Internal first, when
 * the device does not list its own (CLOCK_LIST). Values are the SET_CLOCK
 * enums (clarett.h).
 */
static const struct clarett_clock_src clarett_clock_srcs[] = {
	{ "Internal", CLARETT_CLOCK_INTERNAL },
	{ "S/PDIF",   CLARETT_CLOCK_SPDIF },
	{ "ADAT",     CLARETT_CLOCK_ADAT },
};

static const struct clarett_clock_src red_clock_srcs[] = {
	{ "Internal",  CLARETT_CLOCK_INTERNAL },
	{ "Wordclock", CLARETT_CLOCK_WORDCLOCK },
	{ "ADAT 1",    CLARETT_CLOCK_ADAT },
	{ "ADAT 2",    CLARETT_CLOCK_ADAT2 },
	{ "S/PDIF",    CLARETT_CLOCK_SPDIF },
	{ "Dante",     CLARETT_CLOCK_DANTE },
	{ "Loop Sync", CLARETT_CLOCK_LOOPSYNC },
};

/* Neither family: Internal clock only, the wildcard relay. */
static const struct clarett_clock_src internal_only[] = {
	{ "Internal", CLARETT_CLOCK_INTERNAL },
};

const struct clarett_family clarett_family_clarett = {
	.name = "Clarett",
	.has_midi = true,
	.notify_word = true,
	.loopback_last = true,
	.clock_srcs = clarett_clock_srcs,
	.n_clock_srcs = ARRAY_SIZE(clarett_clock_srcs),
};

static const struct clarett_family clarett_family_red = {
	.name = "Red",
	.fw_front = true,
	.notify_word = true,
	.clock_srcs = red_clock_srcs,
	.n_clock_srcs = ARRAY_SIZE(red_clock_srcs),
};

static const struct clarett_family clarett_family_unknown = {
	.name = "Thunderbolt Audio",
	.clock_srcs = internal_only,
	.n_clock_srcs = ARRAY_SIZE(internal_only),
};

/*
 * The model names, by the MODEL_ID {family, model} read from each unit. Only
 * IDs read from a unit go here: a model not listed (the Red 16Line, 4Pre and
 * 8Pre have not been read) is named by its family. The card ID ALSA derives
 * from the name (C8PreX, R8Line) is what users and saved states know a card
 * by, so keep the names stable. udev/79-clarett-naming.rules names the models
 * for udev and PipeWire from the same IDs; a new model needs its line there
 * too.
 */
static const struct {
	u8 family;
	u8 model;
	const char *name;
} clarett_model_names[] = {
	{ MODEL_ID_FAMILY_CLARETT, 1, "Clarett 8Pre" },
	{ MODEL_ID_FAMILY_CLARETT, 2, "Clarett 8PreX" },
	{ MODEL_ID_FAMILY_CLARETT, 3, "Clarett 4Pre" },
	{ MODEL_ID_FAMILY_CLARETT, 4, "Clarett 2Pre" },
	{ MODEL_ID_FAMILY_RED,     6, "Red 8Line" },
};

/*
 * Identification: the device decides, and there is deliberately no override.
 * The whole line shares PCI id 1cb5:0002 and an identical pre-mailbox register
 * surface. STREAM_INFO{band 0} answers {u16 playback_ch, u16 capture_ch}: the
 * readiness test, and the stream geometry the rings and the PCM are sized
 * from. MODEL_ID {family, model} names the model and its family; a unit that
 * does not answer it is placed in its family by the FPGA word (register
 * 0x000). Every per-model layout the driver needs, the device reports.
 */

/*
 * STREAM_INFO's converter latencies at one band into c->lat_play/lat_cap: a
 * for playback and b for record, taken from the field order (unmeasured; a + b
 * is the measured round trip). A reply too short to carry them, or a figure
 * past CLARETT_MAX_CONV_FRAMES, leaves that band at 0 (none reported).
 */
static void clarett_stream_latency(struct clarett *c, u8 band, const u8 *r,
				   u16 size, bool quiet)
{
	u32 a, b;

	c->lat_play[band] = 0;
	c->lat_cap[band] = 0;
	if (size < 12)
		return;
	a = clarett_get_le32(r + 4);
	b = clarett_get_le32(r + 8);
	if (a > CLARETT_MAX_CONV_FRAMES || b > CLARETT_MAX_CONV_FRAMES) {
		if (!quiet)
			dev_warn(&c->pci->dev,
				 "STREAM_INFO{%u}: converter latency %u/%u frames out of range; not reported\n",
				 band, a, b);
		return;
	}
	c->lat_play[band] = a;
	c->lat_cap[band] = b;
}

/*
 * STREAM_INFO{band}: the device's stream geometry at one speed band, and its
 * converter latencies (clarett_stream_latency()). Returns 0 with the pair
 * filled in, -EIO if the device refused the read (status != 0, or a reply too
 * short to hold the pair), or the transport error. The reply is copied out
 * under mbox_lock, so another command (a meter read, say) cannot overwrite it
 * mid-parse. When not quiet, every failure logs the raw response.
 */
static int clarett_stream_info(struct clarett *c, u8 band, u16 *playback,
			       u16 *capture, bool quiet)
{
	u8 r[12];
	u16 size;
	u32 status;
	int err;

	err = clarett_fcp_read(c, FCP_STREAM_INFO, &band, 1, r, sizeof(r),
			       &size, &status);
	if (err) {
		if (!quiet)
			dev_warn(&c->pci->dev,
				 "STREAM_INFO{%u}: transport failed (%d)\n",
				 band, err);
		return err;
	}
	*playback = clarett_get_le16(r);
	*capture  = clarett_get_le16(r + 2);
	if (status != FCP_RESP_ERR_OK || size < 4) {
		if (!quiet)
			dev_warn(&c->pci->dev,
				 "STREAM_INFO{%u}: bad response (status=%u size=%u raw playback=%u capture=%u)\n",
				 band, status, size, *playback, *capture);
		return -EIO;
	}
	clarett_stream_latency(c, band, r, size, quiet);
	return 0;
}

/*
 * MODEL_ID {0, 8}: the device's {family, model} into c->id_family/id_model.
 * Sets c->id_ok only on a full answer; a firmware that refuses the query is
 * placed in its family by register 0x000 instead.
 */
static void clarett_read_model_id(struct clarett *c)
{
	u8 req[8], r[8];
	u16 size;
	u32 status;

	c->id_ok = false;
	clarett_put_le32(req, 0);
	clarett_put_le32(req + 4, sizeof(r));
	if (clarett_fcp_read(c, FCP_MODEL_ID, req, sizeof(req), r, sizeof(r),
			     &size, &status) ||
	    status != FCP_RESP_ERR_OK || size < sizeof(r))
		return;
	c->id_family = clarett_get_le32(r);
	c->id_model = clarett_get_le32(r + 4);
	c->id_ok = true;
}

/* The unit's family: MODEL_ID, else register 0x000. */
static const struct clarett_family *clarett_family_of(struct clarett *c)
{
	u32 family = c->id_family;

	if (!c->id_ok) {
		/* the FPGA word: 0x0320 Clarett, 0x0420 Red, in bits 31:16 */
		switch (clarett_rl(c, REG_CAPS) >> 16) {
		case 0x0320:
			family = MODEL_ID_FAMILY_CLARETT;
			break;
		case 0x0420:
			family = MODEL_ID_FAMILY_RED;
			break;
		default:
			family = 0;
		}
	}
	if (family == MODEL_ID_FAMILY_CLARETT)
		return &clarett_family_clarett;
	if (family == MODEL_ID_FAMILY_RED)
		return &clarett_family_red;
	return &clarett_family_unknown;
}

/* The name clarett_model_names[] gives the unit's MODEL_ID, or NULL. */
static const char *clarett_model_name(struct clarett *c)
{
	int i;

	for (i = 0; c->id_ok && i < ARRAY_SIZE(clarett_model_names); i++)
		if (clarett_model_names[i].family == c->id_family &&
		    clarett_model_names[i].model == c->id_model)
			return clarett_model_names[i].name;
	return NULL;
}

/*
 * Ask the device who it is: STREAM_INFO{band 0}, which also sets the stream
 * geometry (c->playback_ch, c->capture_ch), then MODEL_ID, which sets c->name.
 * Returns the unit's family. Returns NULL only when the device gave no usable
 * geometry, which is fatal to probe; *collapsed says why: true = the read
 * failed or was refused (usually "not ready yet, retry"), false = a width
 * outside 1..CLARETT_MAX_STREAM_CHANS.
 */
const struct clarett_family *
clarett_detect_model(struct clarett *c, bool *collapsed, bool quiet)
{
	const struct clarett_family *f;
	u16 pb, cap;

	/* when not quiet, every failure logs the raw response */
	*collapsed = clarett_stream_info(c, 0, &pb, &cap, quiet) != 0;
	if (*collapsed)
		return NULL;
	if (!pb || !cap || pb > CLARETT_MAX_STREAM_CHANS ||
	    cap > CLARETT_MAX_STREAM_CHANS) {
		if (!quiet)
			dev_warn(&c->pci->dev,
				 "STREAM_INFO{0}: stream geometry playback=%u capture=%u outside 1..%u\n",
				 pb, cap, CLARETT_MAX_STREAM_CHANS);
		return NULL;
	}
	c->playback_ch = pb;
	c->capture_ch = cap;

	clarett_read_model_id(c);
	f = clarett_family_of(c);
	c->name = clarett_model_name(c) ?: f->name;
	return f;
}

/*
 * Say how the unit was identified: quietly when MODEL_ID named it, otherwise
 * with the answer to add to clarett_model_names[] (and the udev rules).
 */
void clarett_log_ident(struct clarett *c)
{
	if (clarett_model_name(c)) {
		dev_dbg(&c->pci->dev, "%s: identified by MODEL_ID {%u, %u}\n",
			c->name, c->id_family, c->id_model);
		return;
	}
	if (c->id_ok)
		dev_info(&c->pci->dev,
			 "unlisted model (MODEL_ID {%u, %u}, playback=%u capture=%u, 0x000 = 0x%08x): named %s\n",
			 c->id_family, c->id_model, c->playback_ch,
			 c->capture_ch, clarett_rl(c, REG_CAPS), c->name);
	else
		dev_warn(&c->pci->dev,
			 "MODEL_ID unanswered (playback=%u capture=%u, 0x000 = 0x%08x): named %s\n",
			 c->playback_ch, c->capture_ch,
			 clarett_rl(c, REG_CAPS), c->name);
}

/*
 * Read which speed bands the device runs and how many leading capture channels
 * it writes in each: STREAM_INFO's capture word at bands 1 and 2 (band 0 is the
 * full width by definition), into c->rx_live[] and c->speed_bands. A band the
 * device does not answer, or answers with a width outside the frame, ends the
 * list, with a warning: its rates and those above are not offered (every model
 * of the line runs all three).
 */
void clarett_read_rx_live(struct clarett *c)
{
	u8 width = c->capture_ch;
	unsigned int band;

	/* a band not offered is never used; full width keeps it harmless */
	for (band = 0; band < CLARETT_SPEED_BANDS; band++)
		c->rx_live[band] = width;
	for (band = 1; band < CLARETT_SPEED_BANDS; band++) {
		u16 pb, cap;
		int err;

		err = clarett_stream_info(c, band, &pb, &cap, false);
		if (!err && (!cap || cap > width)) {
			dev_warn(&c->pci->dev,
				 "STREAM_INFO{%u}: capture width %u outside 1..%u\n",
				 band, cap, width);
			err = -ERANGE;
		}
		if (err) {
			dev_warn(&c->pci->dev,
				 "STREAM_INFO{%u} unusable: offering only the rates below it\n",
				 band);
			break;
		}
		c->rx_live[band] = cap;
	}
	c->speed_bands = band;
	dev_dbg(&c->pci->dev,
		"speed bands %u, capture channels live per band: %u/%u/%u\n",
		c->speed_bands, c->rx_live[0], c->rx_live[1], c->rx_live[2]);
	dev_dbg(&c->pci->dev,
		"converter latency per band, playback/capture: %u/%u %u/%u %u/%u frames\n",
		c->lat_play[0], c->lat_cap[0], c->lat_play[1], c->lat_cap[1],
		c->lat_play[2], c->lat_cap[2]);
}

/* PORT_NAME{id} into buf, printable ASCII only; false if refused or empty. */
static bool clarett_port_name(struct clarett *c, u16 id, char *buf,
			      size_t len)
{
	u8 req[2], r[CLARETT_CLOCK_NAME_LEN];
	u16 size;
	u32 status;
	size_t i;

	clarett_put_le16(req, id);
	if (clarett_fcp_read(c, FCP_PORT_NAME, req, sizeof(req), r, sizeof(r),
			     &size, &status) || status != FCP_RESP_ERR_OK)
		return false;
	size = min_t(size_t, size, min(sizeof(r), len - 1));
	for (i = 0; i < size && r[i]; i++) {
		if (r[i] < 0x20 || r[i] > 0x7e)
			return false;
		buf[i] = r[i];
	}
	buf[i] = '\0';
	return i > 0;
}

/* The family's list as the Clock Source list, when the device gave none. */
static void clarett_family_clock_srcs(struct clarett *c)
{
	const struct clarett_family *f = c->family;
	unsigned int i;

	c->n_clock_srcs = min_t(unsigned int, f->n_clock_srcs,
				CLARETT_MAX_CLOCK_SRCS);
	for (i = 0; i < c->n_clock_srcs; i++)
		c->clock_srcs[i] = f->clock_srcs[i];
}

/*
 * Build the "Clock Source" items from the device: CLOCK_LIST gives each
 * source's SET_CLOCK value and name id, PORT_NAME the name. This is what the
 * vendor driver does, and it is where the 2Pre's S/PDIF value (4, not the
 * other Claretts' 3) comes from. A name the device will not give is taken from
 * the family's list for that value, else made up from the value; a list the
 * device will not give falls back to the family's.
 */
void clarett_read_clock_srcs(struct clarett *c)
{
	const struct clarett_family *f = c->family;
	u8 r[4 * CLARETT_MAX_CLOCK_SRCS];
	unsigned int i, j, n;
	u16 size;
	u32 status;

	c->n_clock_srcs = 0;
	if (clarett_fcp_read(c, FCP_CLOCK_LIST, NULL, 0, r, sizeof(r), &size,
			     &status) || status != FCP_RESP_ERR_OK) {
		dev_warn(&c->pci->dev,
			 "CLOCK_LIST unanswered: using the %s family's clock sources\n",
			 f->name);
		clarett_family_clock_srcs(c);
		return;
	}

	n = min_t(unsigned int, size, sizeof(r)) / 4;
	for (i = 0; i < n; i++) {
		struct clarett_clock_src *src = &c->clock_srcs[c->n_clock_srcs];
		char *name = c->clock_names[c->n_clock_srcs];
		u16 value = clarett_get_le16(r + 4 * i);
		u16 id = clarett_get_le16(r + 4 * i + 2);

		/* name id 0 is the empty string: the end of the list */
		if (!id)
			break;
		if (value > U8_MAX)
			continue;
		if (!clarett_port_name(c, id, name, CLARETT_CLOCK_NAME_LEN)) {
			snprintf(name, CLARETT_CLOCK_NAME_LEN, "Source %u",
				 value);
			for (j = 0; j < f->n_clock_srcs; j++)
				if (f->clock_srcs[j].value == value)
					strscpy(name, f->clock_srcs[j].name,
						CLARETT_CLOCK_NAME_LEN);
		}
		src->name = name;
		src->value = value;
		c->n_clock_srcs++;
	}

	if (!c->n_clock_srcs) {
		dev_warn(&c->pci->dev,
			 "CLOCK_LIST empty: using the %s family's clock sources\n",
			 f->name);
		clarett_family_clock_srcs(c);
		return;
	}
	for (i = 0; i < c->n_clock_srcs; i++)
		dev_dbg(&c->pci->dev, "clock source %u: %s = %u\n", i,
			c->clock_srcs[i].name, c->clock_srcs[i].value);
}

/*
 * Where the capture stream's loopback pair is: STREAM_CHANS_RX{band 0} lists
 * every capture channel with its port class, and the pair is the first two
 * adjacent LOOP channels. Returns the first one's index, 0 if there is no such
 * pair, or a negative error if the device gave no usable list.
 */
static int clarett_find_loopback(struct clarett *c)
{
	size_t len = (size_t)c->capture_ch * CLARETT_CHAN_REC_BYTES;
	u8 req[6] = { 0 };
	unsigned int i, n;
	u16 size;
	u32 status;
	u8 *r;
	int err;

	r = kmalloc(len, GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	/* band 0, first channel 0, then a count the device ignores */
	clarett_put_le16(req + 4, c->capture_ch);
	err = clarett_fcp_read(c, FCP_STREAM_CHANS_RX, req, sizeof(req), r,
			       len, &size, &status);
	if (!err && (status != FCP_RESP_ERR_OK || !size))
		err = -EIO;
	if (err)
		goto out;

	n = min_t(size_t, size, len) / CLARETT_CHAN_REC_BYTES;
	err = 0;
	for (i = 0; i + 1 < n; i++) {
		u8 *a = r + i * CLARETT_CHAN_REC_BYTES;
		u8 *b = a + CLARETT_CHAN_REC_BYTES;

		if (clarett_get_le16(a + 6) == CLARETT_PORT_CLASS_LOOP &&
		    clarett_get_le16(b + 6) == CLARETT_PORT_CLASS_LOOP) {
			err = i;
			break;
		}
	}
out:
	kfree(r);
	return err;
}

/*
 * Set c->rx_loopback_at for a family that moves the loopback pair to the end of
 * each capture frame (loopback_last), from the device's channel list; without
 * one the stream keeps the device's order. The pair must be live at every
 * offered speed,
 * since the reorder assumes S/MUX removes only channels after it; otherwise
 * the stream is left in the device's order. Run after clarett_read_rx_live().
 */
void clarett_read_rx_layout(struct clarett *c)
{
	u8 live = c->rx_live[c->speed_bands - 1];
	int at;

	c->rx_loopback_at = 0;
	if (!c->family->loopback_last)
		return;

	at = clarett_find_loopback(c);
	if (at < 0) {
		dev_warn(&c->pci->dev,
			 "capture channel list unanswered (%d): leaving the capture order alone\n",
			 at);
		return;
	}
	if (at <= 0 || at + 2 > live) {
		if (at)
			dev_warn(&c->pci->dev,
				 "loopback pair at capture channel %d is not live at every speed (%u live); leaving the capture order alone\n",
				 at, live);
		return;
	}
	c->rx_loopback_at = at;
	dev_dbg(&c->pci->dev, "loopback pair at capture channel %d\n", at);
}

/*
 * Whether to create the MIDI device: from MIDI_INFO, the device's own count of
 * its MIDI ports (any port at all), else the family's default.
 */
void clarett_read_midi_ports(struct clarett *c)
{
	const struct clarett_family *f = c->family;
	u8 r[4];
	u16 size;
	u32 status;
	u16 a, b;

	if (clarett_fcp_read(c, FCP_MIDI_INFO, NULL, 0, r, sizeof(r), &size,
			     &status) || status != FCP_RESP_ERR_OK ||
	    size < sizeof(r)) {
		dev_warn(&c->pci->dev,
			 "MIDI_INFO unanswered: using the %s family's default (%s)\n",
			 f->name, f->has_midi ? "MIDI" : "no MIDI");
		c->has_midi = f->has_midi;
		return;
	}

	a = clarett_get_le16(r);
	b = clarett_get_le16(r + 2);
	c->has_midi = a || b;
	dev_dbg(&c->pci->dev, "MIDI_INFO: %u/%u MIDI ports\n", a, b);
}
