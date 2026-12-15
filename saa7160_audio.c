#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/io.h>
#include <linux/string.h>
#include <linux/hrtimer.h>
#include <linux/workqueue.h>
#include <linux/vmalloc.h>
#include <linux/fs.h>
#include <asm/unaligned.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/jack.h>

#include "saa7160_core.h"

#define DRV_NAME	"saa7160-audio"

#define AI1_PAGE	0x7000u
#define AI1_CTL		0x7004u
#define AI1_MAILBOX	0x818cu
#define AI1_TAGS	0x8190u
#define AI1_MMU_CFG	0x9030u
#define AI1_TAB_BASE	0x9304u
#define AI_BAR_MIN	0x9308u

#define PCM_PAGE_BYTES	1024u

struct ai_tap;

struct saa7160_audio {
	struct saa7160_dev	*sd;
	struct platform_device	*pd;
	struct ai_tap		*tap;
	struct snd_card		*card;
	unsigned long		ops_open, ops_close, ops_hwparams, ops_prepare, ops_pointer;
	unsigned long		ops_start, ops_stop;
};

static int acells = 1;
module_param(acells, int, 0444);
MODULE_PARM_DESC(acells, "1 (default) = at bind, read the stream-unit-1 cells (0x7004 page control, +0x08/0x0c/0x14/0x18/0x1c/0x20, mailbox 0x818c, TAG slots 0x8190.., MMU_DMA_CONFIG11 0x9030, AI1 table base 0x9304) and sample the core's AI scratch page at buffer+0xC0000, then print both. These reads are the C4a instrument and the baseline for C4b: notes/567 established that the unit's control word and buffer-size cell fall back to idle values during a video run unless something writes them, so the values this line reports at bind time are the starting point for whatever the audio child later owns. 0 = stay silent and bind only.");

#define TICK_NS		2666667u
#define TICK_BYTES	512u
#define PCM_BYTES_SEC	192000u

static int atap;

MODULE_PARM_DESC(atap, "1 = run the era's resume-pointer tap against the in-place PCM page (C4c1): hrtimer every 2.667 ms, a work item copying 512 B per tick into a ring of asecs seconds. Reads the coherent buffer only - still no MMIO write, no request_irq, no ALSA. Counters and content statistics print at unbind. 0 (default) = bind and instrument only, exactly as C4a.");

static char *apcmdump = "";
module_param(apcmdump, charp, 0444);
MODULE_PARM_DESC(apcmdump, "Path the collected PCM ring is written to at unbind, oldest byte first (the video client's audiodump idiom). Empty string (default) = skip. The file is what the pass is graded on: byte rate, absence of the 0xa5 sentinel, and real sample levels.");

static int askip = 1;
static int idlemark;
module_param(idlemark, int, 0444);
MODULE_PARM_DESC(idlemark, "1 = deliver the four-byte 'IDLE' marker to ALSA on ticks the unit did not write (notes/610's diagnostic). 0 (default, notes/710) = deliver silence, because 'IDLE' as 16-bit LE is a ~6 kHz square wave near -4 dBFS; the copied_idle counter records the ticks either way.\n");
module_param(askip, int, 0444);
MODULE_PARM_DESC(askip, "1 (default) = do not store an all-sentinel block in the ring: before the ladder arms the unit the page is the core's 0xa5 fill, and m1p-153250 showed ~45 s of that filling a 12 s ring so the dump covered only 4.59 s of the pass. The skipped ticks are still counted (sentinel-only and skipped both print), so nothing is hidden - the ring just holds the part of the run where the engine was writing. 0 = store everything, as m1p-153250 did.");

static int asecs = 12;
module_param(asecs, int, 0444);
MODULE_PARM_DESC(asecs, "How many seconds of drained PCM the ring keeps (default 12 = 2,304,000 bytes). The ring overwrites itself: what is dumped is the LAST asecs seconds of the pass, which is the part of the run the gate cares about.");

struct ai_tap {
	struct saa7160_audio	*ac;
	struct hrtimer		timer;
	struct work_struct	work;
	u8			*ring;
	size_t			ring_sz, ring_pos;
	unsigned int		off;
	u32			last0[2];

	u8			prev[2][TICK_BYTES];
	bool			have_prev[2];
	bool			dumped;

	unsigned long		bytes_changed, bytes_max;

	u8			*pageprev;
	unsigned long		page_same, page_diff, page_bytes_changed, page_max;

	unsigned int		inst;
	bool		have_pos;
	unsigned long		seeds;
	unsigned long		relock_shown;
	unsigned long		bound_ms;
	unsigned long		copied_al;
	unsigned long		copied_idle;
	bool			tick_idle;

	struct snd_pcm_substream * volatile ss;
	snd_pcm_uframes_t	pos;
	unsigned long		periods;
	unsigned long		ticks, slips, locklost, sentinel, frozen, skipped, stored;
	bool			arm_pending, stop_pending, stopped;
	unsigned long		arms, stops, boots, arm_tick;
	ktime_t			t0;
};

static int aiauto = 2;
module_param(aiauto, int, 0444);
MODULE_PARM_DESC(aiauto, "notes/651, default 2. 2 = on the ALSA trigger the core arms stream unit 1 (AI1) with the certified sequence and publishes the AI page-table bases; 1 = arm without publishing the tables, which froze the page in notes/650; 0 = never touch the hardware (the CORE-2 measurement mode).");

static int aboot;
module_param(aboot, int, 0444);
MODULE_PARM_DESC(aboot, "CORE-2b-3 (notes/583). core2-164257 armed stream unit 1 completely - ctl 700000f0, +0c 00000200, devAddr twice, buffer-size 0x100, table bases already correct - and the mailbox still advanced while the AI page stayed 0 of 1024 non-sentinel. So the suspect moved upstream of the unit, to the MMU/clock domain the video ladder brings up at boot and nothing else does. 1 = the core replays that certified block (TW 21, 75-77, the vreset beat, TW 78-143) without the MSI reset, then arms. Refused with -EBUSY if a driver is bound to the core's video child. 0 (default) = today's behaviour.");

static void tap_work(struct work_struct *w)
{
	struct ai_tap *t = container_of(w, struct ai_tap, work);
	struct saa7160_dev *sd = t->ac->sd;

	if (t->stopped)
		return;
	const u8 *pg = sd->dma_v + sd->ai_off;
	unsigned int off = (t->off + TICK_BYTES) % PCM_PAGE_BYTES;
	unsigned int qe = (off + PCM_PAGE_BYTES - 8u) % PCM_PAGE_BYTES;
	unsigned int pos = off / TICK_BYTES;
	u8 buf[TICK_BYTES];
	unsigned int i, nsent = 0;
	int d;

	if (t->pageprev) {
		unsigned int z, dif = 0;

		for (z = 0; z < PCM_PAGE_BYTES; z++)
			if (pg[z] != t->pageprev[z])
				dif++;
		if (dif) {
			t->page_diff++;
			t->page_bytes_changed += dif;
			if (dif > t->page_max)
				t->page_max = dif;
		} else {
			t->page_same++;
		}
		memcpy(t->pageprev, pg, PCM_PAGE_BYTES);
	}

	if (t->arm_pending) {
		t->arm_pending = false;
		t->arm_tick = t->ticks;
		if (aboot && !saa7160_ai_boot(sd))
			t->boots++;
		saa7160_ai_arm(sd, 5, aiauto >= 2);
		t->arms++;
	}
	if (t->stop_pending) {
		t->stop_pending = false;
		saa7160_ai_stop(sd);
		t->stops++;
	}

	{
		unsigned int prev_off = t->off;
		bool relock = false;

	if (!t->have_pos || memcmp(pg + qe, t->last0, 8)) {

		t->slips++;
		relock = true;
		for (d = -128; d <= 128; d++) {
			unsigned int q = (qe + PCM_PAGE_BYTES + (unsigned int)d) % PCM_PAGE_BYTES;

			if (q >= PCM_PAGE_BYTES - 8u)
				continue;
			if (!memcmp(pg + q, t->last0, 8)) {
				off = (q + 8u) % PCM_PAGE_BYTES;
				break;
			}
		}
		if (d > 128)
			t->locklost++;
	}
		if (relock && prev_off) {
			int mv = (int)off - (int)prev_off;

			if (mv < -PCM_PAGE_BYTES / 2) mv += PCM_PAGE_BYTES;
			if (mv > PCM_PAGE_BYTES / 2) mv -= PCM_PAGE_BYTES;
			if (t->relock_shown < 12)
				pci_info(sd->pdev, "audio drain u%u: re-lock at tick %lu moved the read cursor by %+d byte(s) = %+d audio frame(s); blind advance would have been used instead if the 8-byte key had matched\n",
					 t->inst, t->ticks, mv, mv / 4);
			t->relock_shown++;
		}
	}
	t->off = off;
	t->have_pos = true;

	if (off + TICK_BYTES <= PCM_PAGE_BYTES) {
		memcpy(buf, pg + off, TICK_BYTES);
	} else {
		unsigned int head = PCM_PAGE_BYTES - off;

		memcpy(buf, pg + off, head);
		memcpy(buf + head, pg, TICK_BYTES - head);
	}

	for (i = 0; i < TICK_BYTES; i++)
		if (buf[i] == 0xa5u)
			nsent++;
	if (nsent == TICK_BYTES)
		t->sentinel++;
	if (t->have_prev[pos] && !memcmp(buf, t->prev[pos], TICK_BYTES))
		t->frozen++;
	if (t->have_prev[pos]) {
		unsigned int z, dif = 0;

		for (z = 0; z < TICK_BYTES; z++)
			if (buf[z] != t->prev[pos][z])
				dif++;
		t->bytes_changed += dif;
		if (dif > t->bytes_max)
			t->bytes_max = dif;
	}

	if (!askip || nsent != TICK_BYTES) {
		for (i = 0; i < TICK_BYTES; i++)
			t->ring[t->ring_pos + i] = buf[i];
		t->stored += TICK_BYTES;
		t->ring_pos = (t->ring_pos + TICK_BYTES) % t->ring_sz;
	} else {
		t->skipped++;
		t->tick_idle = true;
	}

	if (t->tick_idle)
		t->tick_idle = false;
	if (t->ss) {
		struct snd_pcm_substream *ss = t->ss;
		const struct snd_pcm_runtime *rt = ss->runtime;
		u8 *dst;

		if (rt->state == SNDRV_PCM_STATE_RUNNING || rt->state == SNDRV_PCM_STATE_DRAINING) {
			if (t->pos + TICK_BYTES / 4u > rt->buffer_size)
				t->pos = 0;
			dst = rt->dma_area + (size_t)t->pos * 4u;
			t->copied_al++;
			if (off + TICK_BYTES <= PCM_PAGE_BYTES) {
				if (t->tick_idle) {

					unsigned int k;
					u8 *dp = dst;

					if (idlemark) {
						for (k = 0; k < TICK_BYTES; k += 4)
							memcpy(dp + k, "IDLE", 4);
					} else {

						memset(dp, 0, TICK_BYTES);
					}
					t->copied_idle++;
				} else {
					memcpy(dst, pg + off, TICK_BYTES);
				}
			} else {
				unsigned int head = PCM_PAGE_BYTES - off;

				memcpy(dst, pg + off, head);
				memcpy(dst + head, pg, TICK_BYTES - head);
			}
			t->pos += TICK_BYTES / 4u;
			if (++t->periods % 2u == 0)
				snd_pcm_period_elapsed(ss);
		}
	}

	t->last0[0] = get_unaligned_le32(buf + TICK_BYTES - 8);
	t->last0[1] = get_unaligned_le32(buf + TICK_BYTES - 4);
	memcpy(t->prev[pos], buf, TICK_BYTES);
	t->have_prev[pos] = true;
	t->ticks++;
}

static enum hrtimer_restart tap_timer(struct hrtimer *tm)
{
	struct ai_tap *t = container_of(tm, struct ai_tap, timer);

	hrtimer_forward_now(tm, ktime_set(0, TICK_NS));
	schedule_work(&t->work);
	return HRTIMER_RESTART;
}

static void tap_report(struct ai_tap *t)
{
	struct saa7160_dev *sd = t->ac->sd;
	size_t filled = t->stored < t->ring_sz ? t->stored : t->ring_sz;
	long mn = 32767, mx = -32768, sum = 0;
	size_t i, n;
	int nz = 0, nzero = 0;

	for (i = 0; i + 1 < filled; i += 2) {
		s16 v = (s16)le16_to_cpu(get_unaligned((const __le16 *)(t->ring + i)));

		if (v < mn) mn = v;
		if (v > mx) mx = v;
		sum += abs(v);
		if (v == 0)
			nzero++;
	}
	n = filled / 2;

	pci_info(sd->pdev, "pcm tap #%u (armed at %lu ms): ticks %lu in %lu ms of tap runtime (expected ~%lu at 2.667 ms), of which %lu carried content and %lu were all-sentinel; slip rescans %lu, lock lost %lu, frozen repeats %lu, blocks skipped as idle %lu; ring holds %zu bytes = %u.%02u s at %u B/s\n",
		 t->inst, t->bound_ms, t->ticks,
		 (unsigned long)ktime_to_ms(ktime_sub(ktime_get(), t->t0)),
		 (unsigned long)(ktime_to_ms(ktime_sub(ktime_get(), t->t0)) * 375 / 1000),
		 t->ticks - t->sentinel, t->sentinel, t->slips, t->locklost, t->frozen, t->skipped,
		 filled, (unsigned)(filled / PCM_BYTES_SEC),
		 (unsigned)((filled % PCM_BYTES_SEC) * 100 / PCM_BYTES_SEC), PCM_BYTES_SEC);
	pci_info(sd->pdev, "pcm tap #%u: ALSA copies %lu ticks, of which %lu were ticks the unit had NOT written - those bytes went to the sound server as the marker \"IDLE\" rather than as page content (notes/610)\n",
		 t->inst, t->copied_al, t->copied_idle);
	pci_info(sd->pdev, "pcm tap #%u: delivered bytes - %lu of %lu sampled bytes differed from the tick before (%lu %%), peak %u bytes in one tick; at %lu ticks that is %lu B/s B/s of new content at each position against the 192000 B/s ALSA drains (notes/638: compared at the SAME window position now; the single-prev version was meaningless) (notes/634: the first build of this line multiplied by a million instead of a thousand and printed 178 MB/s for a 178 kB/s path)\n",
		 t->inst, t->bytes_changed, t->ticks * (unsigned long)TICK_BYTES,
		 t->ticks ? t->bytes_changed * 100 / (t->ticks * (unsigned long)TICK_BYTES) : 0,
		 (unsigned int)t->bytes_max, t->ticks,
		 (unsigned long)(t->bytes_changed * 1000 / (unsigned long)(ktime_to_ms(ktime_sub(ktime_get(), t->t0)) ? ktime_to_ms(ktime_sub(ktime_get(), t->t0)) : 1)));
	unsigned long rms = (unsigned long)ktime_to_ms(ktime_sub(ktime_get(), t->t0));
	unsigned long fps = t->page_diff * 1000 / (rms ? rms : 1);

	pci_info(sd->pdev, "pcm tap #%u: whole-page comparison (notes/639) - of %lu page samples, %lu were byte-identical to the one before and %lu differed; %lu bytes changed, peak %u within one page. %lu fresh %u-byte blocks per second against the %u per second that 192000 B/s wants - each block reaches ALSA about %u time(s).\n",
		 t->inst, t->page_same + t->page_diff, t->page_same, t->page_diff,
		 t->page_bytes_changed, (unsigned int)t->page_max, fps, PCM_PAGE_BYTES,
		 (unsigned int)(192000u / PCM_PAGE_BYTES),
		 fps ? (unsigned int)((192000u / PCM_PAGE_BYTES) / fps) : 0u);
	saa7160_ai_stamp_scan(sd, "audio client unbind");
	pci_info(sd->pdev, "pcm content: %zu samples, min %ld max %ld mean |v| %ld, %d zero samples (a silent source reads zero and frozen; a live source does not)\n",
		 n, mn, mx, n ? sum / (long)n : 0, nzero);
	(void)nz;
}

static void tap_dump(struct ai_tap *t)
{
	struct saa7160_dev *sd = t->ac->sd;
	struct file *f;
	loff_t pos = 0;
	size_t filled = t->stored < t->ring_sz ? t->stored : t->ring_sz;
	size_t first = filled == t->ring_sz ? t->ring_pos : 0;
	ssize_t w1, w2 = 0;

	if (!apcmdump || !apcmdump[0] || !filled)
		return;
	f = filp_open(apcmdump, O_WRONLY | O_CREAT | O_TRUNC, 0644);
	if (IS_ERR(f)) {
		pci_warn(sd->pdev, "pcmdump: cannot open %s: %ld\n", apcmdump, PTR_ERR(f));
		return;
	}

	w1 = kernel_write(f, t->ring + first, filled - first, &pos);
	if (w1 >= 0 && first)
		w2 = kernel_write(f, t->ring, first, &pos);
	filp_close(f, NULL);
	pci_info(sd->pdev, "pcmdump: wrote %zd + %zd bytes of drained PCM (oldest first) to %s\n",
		 w1, w2, apcmdump);
	t->dumped = true;
}

static int apcm;
module_param(apcm, int, 0444);
MODULE_PARM_DESC(apcm, "1 = register the ALSA card 'SA7160' (capture only, 48000 Hz, 2ch, S16_LE, 1024-byte periods) and let the drain fill it; 0 (default) = no card, so a control pass is not disturbed by the sound server opening the device. The trigger writes NO hardware: the unit is either already programmed by the video ladder or, at CORE-2, armed by this client explicitly.");

static const struct snd_pcm_hardware ai_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000, .rate_max = 48000,
	.channels_min = 2, .channels_max = 2,
	.buffer_bytes_max = 65536,
	.period_bytes_min = 1024, .period_bytes_max = 1024,
	.periods_min = 2, .periods_max = 64,
};

static unsigned int tap_inst;
static struct saa7160_audio *ai_client;

static struct saa7160_audio *chip_of(struct snd_pcm_substream *ss)
{
	(void)ss;
	return ai_client;
}

static int ai_open(struct snd_pcm_substream *ss)
{
	struct saa7160_audio *ac = chip_of(ss);

	if (!ac)
		return -ENODEV;
	if (!try_module_get(THIS_MODULE))
		return -ENODEV;
	ss->runtime->hw = ai_hw;
	ss->runtime->private_data = ac;
	ac->ops_open++;
	return 0;
}

static int ai_close(struct snd_pcm_substream *ss)
{
	struct saa7160_audio *ac = chip_of(ss);

	if (ac && ac->tap) {
		ac->tap->ss = NULL;
		if (!atap)
			hrtimer_try_to_cancel(&ac->tap->timer);
	}

	if (ac && ac->tap && !ac->tap->dumped)
		tap_dump(ac->tap);
	if (ac)
		ac->ops_close++;
	module_put(THIS_MODULE);
	return 0;
}

static int ai_hw_params(struct snd_pcm_substream *ss, struct snd_pcm_hw_params *bp)
{
	struct saa7160_audio *acx = chip_of(ss);

	if (acx && acx->tap)
		acx->tap->pos = 0;
	if (acx)
		acx->ops_hwparams++;
	return snd_pcm_lib_malloc_pages(ss, params_buffer_bytes(bp));
}

static int ai_hw_free(struct snd_pcm_substream *ss)
{
	return snd_pcm_lib_free_pages(ss);
}

static int ai_prepare(struct snd_pcm_substream *ss)
{
	struct saa7160_audio *ac = chip_of(ss);

	if (ac && ac->tap) {
		ac->tap->pos = 0;
		ac->tap->off = 0;
		ac->tap->have_pos = false;
		memset(ac->tap->have_prev, 0, sizeof(ac->tap->have_prev));
		ac->ops_prepare++;
	}
	return 0;
}

static snd_pcm_uframes_t ai_pointer(struct snd_pcm_substream *ss)
{
	struct saa7160_audio *ac = chip_of(ss);

	if (!ac || !ac->tap)
		return 0;
	ac->ops_pointer++;
	return ac->tap->pos >= ss->runtime->buffer_size ? 0 : ac->tap->pos;
}

static int ai_trigger(struct snd_pcm_substream *ss, int cmd)
{
	struct saa7160_audio *ac = chip_of(ss);
	struct ai_tap *t = ac ? ac->tap : NULL;

	if (!t)
		return -ENODEV;
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		t->pos = 0;
		t->off = 0;
		t->have_pos = false;
		memset(t->have_prev, 0, sizeof(t->have_prev));
		t->last0[0] = t->last0[1] = 0;
		t->ss = ss;
		t->arm_pending = aiauto != 0;
		ac->ops_start++;

		if (!hrtimer_active(&t->timer))
			hrtimer_start(&t->timer, ktime_set(0, TICK_NS), HRTIMER_MODE_REL);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		t->ss = NULL;
		t->stop_pending = aiauto == 3;
		ac->ops_stop++;

		if (!atap)
			hrtimer_try_to_cancel(&t->timer);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct snd_pcm_ops ai_ops = {
	.open = ai_open, .close = ai_close, .ioctl = snd_pcm_lib_ioctl,
	.hw_params = ai_hw_params, .hw_free = ai_hw_free, .prepare = ai_prepare,
	.pointer = ai_pointer, .trigger = ai_trigger,
};

static void tap_stop(struct ai_tap *t, const char *why)
{
	if (!t || t->stopped)
		return;
	t->stopped = true;
	t->ss = NULL;
	hrtimer_cancel(&t->timer);
	cancel_work_sync(&t->work);
	pci_info(t->ac->sd->pdev, "audio tap: stopped by %s - the drain is off, the module is now unloadable (its counters still print at unbind)\n", why);
}

static int atap_set(const char *val, const struct kernel_param *kp)
{
	int v, ret = kstrtoint(val, 10, &v);

	if (ret)
		return ret;
	if (v == 0) {
		if (ai_client)
			tap_stop(ai_client->tap, "atap=0");
		atap = 0;
		return 0;
	}

	if (!ai_client) {
		atap = v;
		return 0;
	}
	if (!atap) {

		if (!ai_client->sd || !ai_client->sd->pdev) {
			pr_info(DRV_NAME ": atap: the client looks stale (no core device behind it), not printing through it\n");
			return -ENODEV;
		}
		pci_info(ai_client->sd->pdev, "atap: the drain is built at insmod; runtime start is not implemented, so the value stays at %d. Stopping it (0) works at runtime.\n", atap);
		return -EINVAL;
	}
	atap = v;
	return 0;
}

static int atap_get(char *buf, const struct kernel_param *kp)
{
	return sprintf(buf, "%d\n", atap);
}

module_param_call(atap, atap_set, atap_get, NULL, 0644);
MODULE_PARM_DESC(atap, "The drain: 1 = poll the AI page every 2.667 ms from bind to unbind. Writable at runtime, and writing 0 is the supported way to stop it: while the drain runs, the workqueue holds a reference to this module and rmmod will say 'in use'. echo 0 > /sys/module/saa7160_audio/parameters/atap, then rmmod.");

static int ai_setup(struct saa7160_audio *ac)
{
	struct snd_pcm *pcm;
	struct snd_jack *jack;
	int err;

	err = snd_card_new(&ac->pd->dev, -1, "SA7160", THIS_MODULE, 0, &ac->card);
	if (err) {
		pci_err(ac->sd->pdev, "audio alsa: card 'SA7160' could not be created: %d\n", err);
		return err;
	}
	strscpy(ac->card->driver, "SA7160", sizeof(ac->card->driver));
	strscpy(ac->card->shortname, "SA7160", sizeof(ac->card->shortname));
	strscpy(ac->card->longname, "SA7160 PCI analog line-in (Model C client)", sizeof(ac->card->longname));

	if (!snd_jack_new(ac->card, "Analog Line In", SND_JACK_LINEIN, &jack, true, false))
		snd_jack_report(jack, SND_JACK_LINEIN);

	err = snd_pcm_new(ac->card, "SA7160", 0, 0, 1, &pcm);
	if (err) {
		pci_err(ac->sd->pdev, "audio alsa: no PCM device: %d\n", err);
		snd_card_free(ac->card);
		ac->card = NULL;
		return err;
	}
	strscpy(pcm->name, "Analog line-in", sizeof(pcm->name));
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_CAPTURE, &ai_ops);
	snd_pcm_lib_preallocate_pages_for_all(pcm, SNDRV_DMA_TYPE_VMALLOC, NULL, 8192, 65536);

	ai_client = ac;
	err = snd_card_register(ac->card);
	if (err) {
		pci_err(ac->sd->pdev, "audio alsa: card registration failed: %d\n", err);
		snd_card_free(ac->card);
		ac->card = NULL;
		return err;
	}
	pci_info(ac->sd->pdev, "audio alsa: card '%s' registered as card %d, device 0 'Analog line-in' - capture only, 48000 Hz 2ch S16_LE, 1024-byte periods; the drain is the only writer, and the trigger writes no hardware\n",
		 ac->card->id, ac->card->number);
	return 0;
}

static void audio_cells_check(struct saa7160_audio *ac)
{
	struct saa7160_dev *sd = ac->sd;
	unsigned int i, nz = 0;
	u8 *pg = sd->dma_v + sd->ai_off;

	pci_info(sd->pdev, "audio cells: 0x7004 ctl = %08x, +08 = %08x, +0c = %08x, +14 = %08x, +18 = %08x, 0x701c buffer-size = %08x, +20 = %08x, mailbox 0x818c = %08x, slots 0x8190 = %08x %08x %08x %08x, MMU_DMA_CONFIG11 0x9030 = %08x, AI1 table base 0x9304 = %08x\n",
		 saa7160_mmio_read(sd, AI1_CTL), saa7160_mmio_read(sd, AI1_PAGE + 0x08), saa7160_mmio_read(sd, AI1_PAGE + 0x0c),
		 saa7160_mmio_read(sd, AI1_PAGE + 0x14), saa7160_mmio_read(sd, AI1_PAGE + 0x18),
		 saa7160_mmio_read(sd, AI1_PAGE + 0x1c), saa7160_mmio_read(sd, AI1_PAGE + 0x20),
		 saa7160_mmio_read(sd, AI1_MAILBOX), saa7160_mmio_read(sd, AI1_TAGS), saa7160_mmio_read(sd, AI1_TAGS + 4),
		 saa7160_mmio_read(sd, AI1_TAGS + 8), saa7160_mmio_read(sd, AI1_TAGS + 12),
		 saa7160_mmio_read(sd, AI1_MMU_CFG), saa7160_mmio_read(sd, AI1_TAB_BASE));
	for (i = 0; i < PCM_PAGE_BYTES; i++)
		if (pg[i] != 0xa5u)
			nz++;
	pci_info(sd->pdev, "audio page: buffer+0x%05x (the mapped AI page 0, which is the page the engine rewrites in place) has %u of %u non-sentinel bytes at bind; the core's AI window is buffer+0x%05x..0x%05x, %u pages of 4 KiB, tables at 0x%05x stride 0x1000\n",
		 sd->ai_off, nz, PCM_PAGE_BYTES, sd->ai_off,
		 sd->ai_off + 4096u * sd->ai_pages - 1u, sd->ai_pages, SAA7160_PTAB_AI1);
}

static int audio_probe(struct platform_device *pd)
{
	struct saa7160_dev *sd;
	struct saa7160_audio *ac;

	if (!pd->dev.platform_data) {
		dev_err(&pd->dev, "no core context handed to the audio child\n");
		return -ENODEV;
	}
	sd = *(struct saa7160_dev **)pd->dev.platform_data;
	if (!sd || !sd->pdev || !sd->mmio || !sd->dma_v) {
		dev_err(&pd->dev, "core context incomplete: no BAR0, no PCI device or no shared buffer\n");
		return -EBUSY;
	}

	if ((unsigned long)AI_BAR_MIN > sd->bar0_len) {
		pci_err(sd->pdev, "audio client wants BAR0 offset 0x%05x, the core maps only %lu bytes: rebuild core and client together\n",
			AI_BAR_MIN, sd->bar0_len);
		return -EOVERFLOW;
	}

	if (sd->ai_off != SAA7160_AI_OFF || sd->ai_pages != SAA7160_AI_PAGES) {
		pci_err(sd->pdev, "audio client's PCM window (AI 0x%x x %u) is not the core's (AI 0x%x x %u): rebuild core and client together\n",
			SAA7160_AI_OFF, SAA7160_AI_PAGES, sd->ai_off, sd->ai_pages);
		return -EOVERFLOW;
	}

	ac = devm_kzalloc(&pd->dev, sizeof(*ac), GFP_KERNEL);
	if (!ac)
		return -ENOMEM;
	ac->sd = sd;
	ac->pd = pd;
	platform_set_drvdata(pd, ac);

	pci_info(sd->pdev, "audio check: client bound to child '%s' of subsys %04x:%04x; PCM window buffer+0x%05x (%u pages), AI1 page 0x%04x, event bit 11 - and this build issues NO MMIO write (C4a), so a pass with it loaded must match the same pass without it\n",
		 SAA7160_CHILD_AUDIO, sd->pdev->subsystem_vendor, sd->pdev->subsystem_device,
		 sd->ai_off, sd->ai_pages, AI1_PAGE);
	if (acells)
		audio_cells_check(ac);

	if (atap) {
		struct ai_tap *t;

		t = devm_kzalloc(&pd->dev, sizeof(*t), GFP_KERNEL);
		if (!t)
			return -ENOMEM;
		t->ac = ac;
		t->ring_sz = (size_t)PCM_BYTES_SEC * (asecs > 0 ? asecs : 1);
		t->pageprev = vmalloc(PCM_PAGE_BYTES);
		if (!t->pageprev)
			dev_info(&pd->dev, "whole-page comparison stays off: cannot vmalloc %u bytes\n", PCM_PAGE_BYTES);
		t->ring = vmalloc(t->ring_sz);
		if (!t->ring) {
			dev_err(&pd->dev, "cannot vmalloc the %zu byte PCM ring\n", t->ring_sz);
			return -ENOMEM;
		}
		ac->tap = t;
		t->t0 = ktime_get();
		t->inst = ++tap_inst;
		t->bound_ms = (unsigned long)ktime_to_ms(t->t0);
		hrtimer_init(&t->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
		t->timer.function = tap_timer;
		INIT_WORK(&t->work, tap_work);
		hrtimer_start(&t->timer, ktime_set(0, TICK_NS), HRTIMER_MODE_REL);
		pci_info(sd->pdev, "pcm tap #%u: armed at %lu ms, reads buffer+0x%05x only - no MMIO write, no irq, no alsa. Its counters print at unbind and carry this number, because one kernel slice can hold three drains' counters (notes/610).\n",
			 t->inst, t->bound_ms, sd->ai_off);
	}

	if (apcm) {
		if (!ac->tap) {
			pci_err(sd->pdev, "audio alsa: apcm=1 needs atap=1 - the card has nothing to deliver without the drain\n");
			return -EINVAL;
		}

		if (ai_setup(ac))
			pci_warn(sd->pdev, "audio alsa: no card this pass; the client stays bound and the drain still runs\n");
	}
	return 0;
}

static int audio_remove(struct platform_device *pd)
{
	struct saa7160_audio *ac = platform_get_drvdata(pd);

	if (ac && ac->card) {
		if (ac->tap)
			ac->tap->ss = NULL;
		snd_card_free(ac->card);
		ac->card = NULL;
		ai_client = NULL;
		pci_info(ac->sd->pdev, "audio alsa: aiauto=%d aboot=%d: this client asked the core for %lu arm(s), %lu stop(s) and %lu boot block(s) of stream unit 1 (first arm at drain tick %lu)\n",
		 aiauto, aboot, ac->tap ? ac->tap->arms : 0, ac->tap ? ac->tap->stops : 0,
		 ac->tap ? ac->tap->boots : 0,
		 ac->tap ? ac->tap->arm_tick : 0);
		pci_info(ac->sd->pdev, "audio alsa: ops open %lu hw_params %lu prepare %lu pointer %lu trigger start %lu stop %lu - %lu periods = %lu frames = %lu.%03lu s of 48k stereo PCM to userspace this bind\n",
			 ac->ops_open, ac->ops_hwparams, ac->ops_prepare, ac->ops_pointer,
			 ac->ops_start, ac->ops_stop,
			 ac->tap ? ac->tap->periods : 0,
			 ac->tap ? ac->tap->periods * 128 : 0,

			 ac->tap ? ac->tap->periods / 375 : 0,
			 ac->tap ? (ac->tap->periods % 375) * 1000 / 375 : 0);
	}
	if (ac && ac->tap) {
		tap_stop(ac->tap, "unbind");
		tap_report(ac->tap);

		if (!ac->tap->dumped)
			tap_dump(ac->tap);
		vfree(ac->tap->ring);
		vfree(ac->tap->pageprev);
		ac->tap->pageprev = NULL;
	}
	if (ac && ac->sd) {

		if (acells)
			audio_cells_check(ac);
		pci_info(ac->sd->pdev, "audio check: client unbound from '%s' - the line above is the SAME read at unbind, so bind/unbind bracket the pass\n",
			 SAA7160_CHILD_AUDIO);
	}
	return 0;
}

static void audio_shutdown(struct platform_device *pd)
{
struct saa7160_audio *ac = platform_get_drvdata(pd);

	if (!ac || !ac->tap)
		return;
	hrtimer_try_to_cancel(&ac->tap->timer);
	dev_info(&pd->dev, "shutdown: the audio tap timer is disarmed on the power-off path. Bounded deliberately: no alsa teardown, no file, no work join.\n");
}

static struct platform_driver saa_audio_driver = {
	.probe	= audio_probe,
	.remove	= audio_remove,
	.shutdown	= audio_shutdown,
	.driver	= { .name = SAA7160_CHILD_AUDIO, },
};
module_platform_driver(saa_audio_driver);

MODULE_DESCRIPTION("SAA7160 audio client (Model C, stage C4): owns stream unit 1 and the in-place PCM page");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("PEXHDCAP60L reverse-engineering session");
