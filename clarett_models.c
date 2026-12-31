// SPDX-License-Identifier: GPL-2.0-only
/*
 * Focusrite Clarett/Red (Thunderbolt) ALSA driver — the model names and
 * identification.
 */
#include <linux/pci.h>
#include <linux/slab.h>
#include "clarett.h"

/*
 * The model names, by the unit's MODEL_ID {family, model}; model 0 names a
 * family's unlisted models. The name is all the driver takes from MODEL_ID:
 * every behaviour follows what the device reports. The IDs of the Red 8Pre,
 * 4Pre and 16Line are expected values, not yet read from a unit; the others
 * have been. The card ID ALSA derives from the name (C8PreX, R8Line) is what
 * users and saved states know a card by, so keep the names stable.
 * udev/79-clarett-naming.rules names the models for udev and PipeWire from the
 * same IDs; a new model needs its line there too.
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
	{ MODEL_ID_FAMILY_RED,     1, "Red 8Pre" },
	{ MODEL_ID_FAMILY_RED,     3, "Red 4Pre" },
	{ MODEL_ID_FAMILY_RED,     5, "Red 16Line" },
	{ MODEL_ID_FAMILY_RED,     6, "Red 8Line" },
	{ MODEL_ID_FAMILY_CLARETT, 0, "Clarett" },
	{ MODEL_ID_FAMILY_RED,     0, "Red" },
	{ MODEL_ID_FAMILY_REDNET,  0, "RedNet" },
};

/*
 * Identification: the device decides, and there is deliberately no override.
 * The whole line shares PCI id 1cb5:0002 and an identical pre-mailbox register
 * surface. STREAM_INFO{band 0} answers {u16 playback_ch, u16 capture_ch}: the
 * readiness test, and the stream geometry the rings and the PCM are sized
 * from. MODEL_ID {family, model} only names the card; a unit that does not
 * answer it gets a generic name. Every layout the driver needs, the device
 * reports.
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
 * Sets c->id_ok only on a full answer.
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

/* The name clarett_model_names[] gives {family, model}, or NULL. */
static const char *clarett_find_name(u32 family, u32 model)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(clarett_model_names); i++)
		if (clarett_model_names[i].family == family &&
		    clarett_model_names[i].model == model)
			return clarett_model_names[i].name;
	return NULL;
}

/* The unit's own name, or NULL if its model is unread or not listed. */
static const char *clarett_model_name(struct clarett *c)
{
	if (!c->id_ok || !c->id_model)
		return NULL;
	return clarett_find_name(c->id_family, c->id_model);
}

/*
 * Ask the device who it is: STREAM_INFO{band 0}, which also sets the stream
 * geometry (c->playback_ch, c->capture_ch), then MODEL_ID, which sets c->name.
 * Returns false only when the device gave no usable geometry, which is fatal to
 * probe; *collapsed says why: true = the read failed or was refused (usually
 * "not ready yet, retry"), false = a width outside 1..CLARETT_MAX_STREAM_CHANS.
 */
bool clarett_detect_model(struct clarett *c, bool *collapsed, bool quiet)
{
	const char *name;
	u16 pb, cap;

	/* when not quiet, every failure logs the raw response */
	*collapsed = clarett_stream_info(c, 0, &pb, &cap, quiet) != 0;
	if (*collapsed)
		return false;
	if (!pb || !cap || pb > CLARETT_MAX_STREAM_CHANS ||
	    cap > CLARETT_MAX_STREAM_CHANS) {
		if (!quiet)
			dev_warn(&c->pci->dev,
				 "STREAM_INFO{0}: stream geometry playback=%u capture=%u outside 1..%u\n",
				 pb, cap, CLARETT_MAX_STREAM_CHANS);
		return false;
	}
	c->playback_ch = pb;
	c->capture_ch = cap;

	clarett_read_model_id(c);
	name = clarett_model_name(c);
	if (!name && c->id_ok)
		name = clarett_find_name(c->id_family, 0);
	c->name = name ?: CLARETT_GENERIC_NAME;
	return true;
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

/* Internal alone, when the device gave no list: its value is the same on all. */
static void clarett_internal_clock_only(struct clarett *c)
{
	c->clock_srcs[0].name = "Internal";
	c->clock_srcs[0].value = CLARETT_CLOCK_INTERNAL;
	c->n_clock_srcs = 1;
}

/*
 * Build the "Clock Source" items from the device: CLOCK_LIST gives each
 * source's SET_CLOCK value and name id, PORT_NAME the name. This is what the
 * vendor driver does, and it is where the 2Pre's S/PDIF value (4, not the
 * other Claretts' 3) comes from. A name the device will not give is made up
 * from the value; without a list, only Internal is offered.
 */
void clarett_read_clock_srcs(struct clarett *c)
{
	u8 r[4 * CLARETT_MAX_CLOCK_SRCS];
	unsigned int i, n;
	u16 size;
	u32 status;

	c->n_clock_srcs = 0;
	if (clarett_fcp_read(c, FCP_CLOCK_LIST, NULL, 0, r, sizeof(r), &size,
			     &status) || status != FCP_RESP_ERR_OK) {
		dev_warn(&c->pci->dev,
			 "CLOCK_LIST unanswered: offering the Internal clock only\n");
		clarett_internal_clock_only(c);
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
		if (!clarett_port_name(c, id, name, CLARETT_CLOCK_NAME_LEN))
			snprintf(name, CLARETT_CLOCK_NAME_LEN, "Source %u",
				 value);
		src->name = name;
		src->value = value;
		c->n_clock_srcs++;
	}

	if (!c->n_clock_srcs) {
		dev_warn(&c->pci->dev,
			 "CLOCK_LIST empty: offering the Internal clock only\n");
		clarett_internal_clock_only(c);
		return;
	}
	for (i = 0; i < c->n_clock_srcs; i++)
		dev_dbg(&c->pci->dev, "clock source %u: %s = %u\n", i,
			c->clock_srcs[i].name, c->clock_srcs[i].value);
}

/*
 * Whether to create the MIDI device: only when MIDI_INFO, the device's own
 * count of its MIDI ports, reports any. The register UART answers alike on
 * units with and without MIDI jacks, so nothing else tells.
 */
void clarett_read_midi_ports(struct clarett *c)
{
	u8 r[4];
	u16 size;
	u32 status;
	u16 a, b;
	int err;

	c->has_midi = false;
	err = clarett_fcp_read(c, FCP_MIDI_INFO, NULL, 0, r, sizeof(r), &size,
			       &status);
	if (err || status != FCP_RESP_ERR_OK || size < sizeof(r)) {
		dev_warn(&c->pci->dev,
			 "MIDI_INFO unanswered (%d): no MIDI device\n", err);
		return;
	}

	a = clarett_get_le16(r);
	b = clarett_get_le16(r + 2);
	c->has_midi = a || b;
	dev_dbg(&c->pci->dev, "MIDI_INFO: %u/%u MIDI ports\n", a, b);
}
