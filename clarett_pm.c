// SPDX-License-Identifier: GPL-2.0-only
/*
 * Focusrite Clarett/Red (Thunderbolt) ALSA driver — system sleep (suspend and
 * resume) and device reset (the PCI core's reset hooks, and the recovery of a
 * stream engine that stopped raising periods).
 */
#include <linux/pci.h>
#include <linux/workqueue.h>
#include <linux/pm.h>
#include <sound/asound.h>
#include <sound/core.h>
#include "clarett.h"

/*
 * System sleep (suspend to idle or RAM, and hibernation). The unit has its own
 * power supply and keeps its settings in flash, so nothing the user set needs
 * replaying; what has to be redone is the host's side of the session: the
 * response-buffer registration, the interrupt enable, the mailbox sequence, and
 * the stream engine, which the streams' re-prepare arms again.
 *
 * Suspend stops every mailbox user first, flushing a pending settings save
 * while the mailbox still works, then drops the device's DMA registration and
 * bus mastering as unload does. It must NOT save the PCI state itself: the PCI
 * core would then leave the device in D0, and with it the parent bridge (in the
 * unit's own Thunderbolt controller) powered while the chain above powers down,
 * which freezes a host behind a Thunderbolt dock on entry to suspend to idle.
 * Left to the core, the device goes to D3hot and keeps its state (it has
 * No_Soft_Reset), and the re-attach after resume redoes the host side.
 */

/*
 * Stop every user of the device and drop its DMA registration and bus
 * mastering, as unload does: what suspend and a reset need alike. hwdep and
 * control calls wait from here until clarett_reattach() (the card is D3hot).
 */
static void clarett_quiesce(struct clarett *c)
{
	/* a re-attach still pending from the last resume */
	cancel_delayed_work_sync(&c->resume_work);
	/* new hwdep/control calls wait */
	snd_power_change_state(c->card, SNDRV_CTL_POWER_D3hot);
	/* and the ones in flight finish */
	snd_power_sync_ref(c->card);

	WRITE_ONCE(c->ctl_ready, false); /* no new notify work from the ISR */
	cancel_delayed_work_sync(&c->follow_work);
	cancel_work_sync(&c->notify_work);
	if (cancel_delayed_work_sync(&c->save_work))
		clarett_data_cmd(c, FCP_ACTIVATE_PERSIST);
	clarett_midi_suspend(c);
	clarett_pcm_suspend(c);

	writel(0, c->bar0 + REG_IRQ0_ENABLE);
	clarett_quiesce_dma(c->pci, c->bar0);
}

static int clarett_suspend(struct device *dev)
{
	struct pci_dev *pci = to_pci_dev(dev);
	struct snd_card *card = pci_get_drvdata(pci);
	struct clarett *c;

	if (!card)
		return 0;
	c = card->private_data;
	/* a recovery not yet started is not needed: resume re-attaches */
	cancel_work_sync(&c->recover_work);
	clarett_quiesce(c);
	return 0;
}

/*
 * Resume runs from a work item a moment after the host is awake, not in the
 * resume callback, which runs while the Thunderbolt link to the unit is still
 * being re-established. The card stays at D3hot until the work finishes, so
 * fcp-server's ioctls and the PCM opens wait for it.
 *
 * The work repeats the attach (clarett_hw_init(), which waits for the device to
 * acknowledge the response address) with the mailbox sequence back at 0, then
 * re-seeds the shadow, restores the monitor enables and the Clock Source, and
 * tells fcp-server to re-read every control, since the front panel may have
 * moved during the sleep. A unit that went away meanwhile (its config space no
 * longer answers) is left for the hotplug removal that follows.
 */
#define CLARETT_RESUME_DELAY_MS	1000

/*
 * Redo the host's side of the session after clarett_quiesce(): the attach with
 * the mailbox sequence back at 0, the shadow, the monitor enables, the Clock
 * Source, a full re-read by fcp-server and MIDI. `why` prefixes the warnings.
 */
static void clarett_reattach(struct clarett *c, const char *why)
{
	struct pci_dev *pci = c->pci;
	int err;

	if (!pci_device_is_present(pci) || readl(c->bar0 + REG_CAPS) == ~0u) {
		dev_warn(&pci->dev,
			 "%s: device not reachable; leaving it to be removed\n",
			 why);
		goto out;
	}

	pci_set_master(pci);
	c->seq = 0;
	c->lost_pending = false;
	c->mbox_wedged = false;
	clarett_hw_init(c);

	err = clarett_seed_shadow(c);
	if (err) {
		dev_warn(&pci->dev, "%s: config shadow seed failed (%d)\n",
			 why, err);
	} else {
		err = clarett_enable_monitor_hw_controls(c);
		if (err)
			dev_warn(&pci->dev,
				 "%s: could not enable monitor hardware mute/dim (%d)\n",
				 why, err);
	}
	clarett_pcm_resume(c);

	WRITE_ONCE(c->ctl_ready, true);
	clarett_schedule_follow(c);
	clarett_hwdep_notify(c, ~0u);
	clarett_midi_resume(c);
out:
	snd_power_change_state(c->card, SNDRV_CTL_POWER_D0);
}

void clarett_resume_work(struct work_struct *work)
{
	struct clarett *c = container_of(work, struct clarett,
					 resume_work.work);

	clarett_reattach(c, "resume");
}

static int clarett_resume(struct device *dev)
{
	struct snd_card *card = dev_get_drvdata(dev);
	struct clarett *c;

	if (!card)
		return 0;
	c = card->private_data;
	schedule_delayed_work(&c->resume_work,
			      msecs_to_jiffies(CLARETT_RESUME_DELAY_MS));
	return 0;
}

DEFINE_SIMPLE_DEV_PM_OPS(clarett_pm, clarett_suspend, clarett_resume);

/*
 * Device reset. The units offer a bus reset only (the secondary bus reset of
 * the unit's own Thunderbolt controller port), which zeroes the stream engine
 * and the mailbox registration but not the settings, which the unit keeps
 * itself. The PCI core saves and restores config space (MSI included) around
 * it and calls these on either side, for a reset through sysfs as for the
 * driver's own recovery below.
 */
static void clarett_reset_prepare(struct pci_dev *pci)
{
	struct snd_card *card = pci_get_drvdata(pci);

	if (card)
		clarett_quiesce(card->private_data);
}

static void clarett_reset_done(struct pci_dev *pci)
{
	struct snd_card *card = pci_get_drvdata(pci);

	if (card)
		clarett_reattach(card->private_data, "reset");
}

const struct pci_error_handlers clarett_err_handlers = {
	.reset_prepare = clarett_reset_prepare,
	.reset_done = clarett_reset_done,
};

/*
 * A stream engine that accepts an arm but never raises a period stays that way
 * until the unit is reset; a reload does not clear it, a bus reset does. When a
 * stream ran CLARETT_SILENT_RUN_MS with no period, clarett_engine_stop() asks
 * for this, once both directions have closed. At most one reset per
 * CLARETT_RECOVER_INTERVAL_MS, so a unit a reset cannot cure is not reset over
 * and over. The try variant: remove() and the PM callbacks hold the device lock
 * while they cancel this work, so waiting for the lock here would deadlock.
 */
void clarett_recover_work(struct work_struct *work)
{
	struct clarett *c = container_of(work, struct clarett, recover_work);
	int err;

	if (READ_ONCE(c->hw_gone) || pci_dev_is_disconnected(c->pci))
		return;
	err = pci_try_reset_function(c->pci);
	if (err)
		dev_warn(&c->pci->dev,
			 "device reset failed (%d); power-cycle the unit\n", err);
	else
		dev_info(&c->pci->dev, "device reset\n");
}

/*
 * From clarett_engine_stop(), after a stream that raised no period: schedule
 * the reset, unless the last was too recent or the device is going away.
 * Returns whether it did, for the warning's wording.
 */
bool clarett_request_recover(struct clarett *c)
{
	unsigned long last = READ_ONCE(c->recover_at);
	unsigned long gap = msecs_to_jiffies(CLARETT_RECOVER_INTERVAL_MS);

	if (!READ_ONCE(c->ctl_ready) || READ_ONCE(c->hw_gone))
		return false;
	if (last && time_before(jiffies, last + gap))
		return false;
	WRITE_ONCE(c->recover_at, jiffies ? jiffies : 1);
	schedule_work(&c->recover_work);
	return true;
}
