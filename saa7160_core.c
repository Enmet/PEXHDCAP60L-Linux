#include <asm/unaligned.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/mutex.h>
#include <linux/dma-mapping.h>
#include <linux/string.h>
#include <linux/minmax.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/delay.h>

#define DRV_NAME	"saa7160_core"

#define VI_PAYLOAD	(720u * 480u * 2u)
#define MSI_ENA_L	0x0c01u

#define FILL_BYTE	0xa5u

#include "saa7160_core.h"

static const struct pci_device_id saa7160_ids[] = {

	{ PCI_DEVICE_SUB(0x1131, 0x7160, 0x7517, 0x12ab) },
	{ 0, }
};
MODULE_DEVICE_TABLE(pci, saa7160_ids);

void saa7160_dma_map_build(struct saa7160_dev *sd)
{
	static const u32 base[4] = { SAA7160_PTAB_CH0, SAA7160_PTAB_CH1,
				     SAA7160_PTAB_AI0, SAA7160_PTAB_AI1 };
	static const u32 stride[4] = { 0x2000, 0x2000, 0x1000, 0x1000 };

	int t, n;

	for (t = 0; t < 4; t++) {

		unsigned int target = (t < 2) ? sd->vi_off  : sd->ai_off;
		unsigned int pages  = (t < 2) ? sd->vi_pages : sd->ai_pages;
		unsigned int entries = (t < 2) ? SAA7160_PTAB_VI_ENTRIES : SAA7160_PTAB_AI_ENTRIES;

		for (n = 0; n < 8; n++) {
			u32 *e = (u32 *)((u8 *)sd->dma_v + base[t] + stride[t] * n);
			unsigned int i;

			for (i = 0; i < entries; i++) {
				dma_addr_t pg = sd->dma_p + target +
						4096ULL * min_t(unsigned int, i, pages - 1);

				e[2 * i] = (u32)pg;
				e[2 * i + 1] = (u32)((u64)pg >> 32);
			}
		}
	}
}
EXPORT_SYMBOL_GPL(saa7160_dma_map_build);

static const struct saa7160_fe_op fe_c650[] = {
	{ 0x98, 0x20, 0x01, 0 },
	{ 0x88, 0x06, 0x00, 0 },
	{ 0x88, 0x03, 0xa2, 0 }, { 0x88, 0x05, 0x01, 0 },
	{ 0x88, 0x08, 0x14, 0 }, { 0x88, 0x09, 0xf2, 0 }, { 0x88, 0x0a, 0x0b, 0 }, { 0x88, 0x0b, 0xd2, 0 },
	{ 0x88, 0x19, 0xde, 0 }, { 0x88, 0x1a, 0x0f, 0 }, { 0x88, 0x1b, 0x00, 0 }, { 0x88, 0x28, 0x0e, 0 },
	{ 0x88, 0x29, 0x03, 0 }, { 0x88, 0x2d, 0x07, 0 }, { 0x88, 0x2f, 0x06, 0 }, { 0x88, 0x4c, 0x0d, 0 },
	{ 0x88, 0x55, 0x00, 0 }, { 0x88, 0x6b, 0x26, 0 }, { 0x88, 0x6c, 0x36, 0 }, { 0x88, 0x6d, 0xf0, 0 },
	{ 0x88, 0x6e, 0x28, 0 }, { 0x88, 0x06, 0x80, 0 }, { 0x88, 0x6f, 0x98, 0 }, { 0x88, 0x64, 0x55, 0 },
	{ 0x88, 0x06, 0x80, 0 },
	{ 0x88, 0x02, 0x40, 0 },
	{ 0x88, 0x06, 0x42, 0 },
};

const struct saa7160_fe_op *saa7160_fe_c650(unsigned int *n)
{
	*n = ARRAY_SIZE(fe_c650);
	return fe_c650;
}
EXPORT_SYMBOL_GPL(saa7160_fe_c650);

#define WLOG_N 512
struct wlog_ent {
	unsigned long j;
	u32 off;
	u32 val;
	char issuer;
};
static struct wlog_ent wlog_ring[WLOG_N];
static atomic_t wlog_idx = ATOMIC_INIT(-1);
static atomic_t wlog_total = ATOMIC_INIT(0);

static unsigned long wlog_issuer[128];
static unsigned int wlog_pages[16];
static u32 mmio_read_guarded(struct saa7160_dev *sd, u32 off);

static unsigned long wlog_pages_other;

void saa7160_wlog(struct saa7160_dev *sd, u32 off, u32 val, char issuer)
{
	if ((unsigned char)issuer < 128)
		wlog_issuer[(unsigned char)issuer]++;
	if (off < 0x10000)
		wlog_pages[off >> 12]++;
	else
		wlog_pages_other++;

	int i = (atomic_inc_return(&wlog_idx) % WLOG_N + WLOG_N) % WLOG_N;

	atomic_inc(&wlog_total);
	wlog_ring[i].j = jiffies;
	wlog_ring[i].off = off;
	wlog_ring[i].val = val;
	wlog_ring[i].issuer = issuer;
}
EXPORT_SYMBOL(saa7160_wlog);

void saa7160_ai_stamp_scan(struct saa7160_dev *sd, const char *why)
{
	unsigned int pg, touched = 0, first = 0xffffffff;
	u32 a1;

	for (pg = 0; pg < sd->ai_pages; pg++) {
		u32 v;

		memcpy(&v, sd->dma_v + sd->ai_off + (size_t)pg * 4096, 4);
		if (v != pg) {
			touched++;
			if (first == 0xffffffff)
				first = pg;
		}
	}
	pci_info(sd->pdev, "ai stamps [%s] (%s): %u of %u scratch pages no longer hold their own stamp; first touched page %s. A page still holding its index was never written this pass, whatever its other bytes look like.\n",
		 "instrument 634a: the build that can take the AI interrupt away",
		 why, touched, sd->ai_pages,
		 first == 0xffffffff ? "none" : "see the map below");
	if (first != 0xffffffff)
		pci_info(sd->pdev, "ai stamps: first touched page %u, buffer offset 0x%05x, physical 0x%08llx\n",
			 first, sd->ai_off + first * 4096,
			 (u64)(sd->dma_p + sd->ai_off + (u64)first * 4096));

	{
		unsigned int p, printed = 0;

		for (p = 0; p < sd->ai_pages && printed < 3; p++) {
			u8 *pg = sd->dma_v + sd->ai_off + (u64)p * 4096;
			unsigned int n, first_ns = 4096, last_ns = 0, blocks = 0;

			for (n = 4; n < 4096; n++)
				if (pg[n] != FILL_BYTE) {
					if (first_ns == 4096)
						first_ns = n;
					last_ns = n;
				}
			if (first_ns == 4096)
				continue;
			for (n = 0; n < 16; n++)
				if (pg[4096 - 256 * (n + 1)] != FILL_BYTE ||
				    pg[4096 - 256 * (n + 1) + 255] != FILL_BYTE)
					blocks++;
			pci_info(sd->pdev, "ai stamps: page %u carries non-sentinel bytes from offset %u to %u (inclusive), %u of 16 quarter-page ends touched\n",
				 p, first_ns, last_ns, blocks);
			printed++;
		}
		if (!printed)
			pci_info(sd->pdev, "ai stamps: no page holds a single non-sentinel byte beyond its stamp word - the drain's content test and this one disagree about nothing here\n");
	}

	if (first != 0xffffffff) {
		u8 *pg = sd->dma_v + sd->ai_off + (u64)first * 4096;
		unsigned int n, sent = 0;
		u16 buckets[8] = { 0 };
		s16 mn = 32767, mx = -32768;
		char hex[16 * 9 + 1];
		int len = 0;

		for (n = 0; n < 2048; n++) {
			s16 v = (s16)le16_to_cpu(*(__le16 *)(pg + 2 * n));

			if (v < mn)
				mn = v;
			if (v > mx)
				mx = v;
			buckets[((u16)v >> 10) & 7]++;
		}
		for (n = 0; n < 1024; n++)
			if (get_unaligned_le32(pg + 4 * n) == 0xa5a5a5a5u)
				sent++;
		for (n = 0; n < 16; n++)
			len += scnprintf(hex + len, sizeof(hex) - len, " %08x",
					 get_unaligned_le32(pg + 4 * n));
		pci_info(sd->pdev, "ai stamps: what is in page %u - 2048 samples min %d max %d, sentinel 32-bit words %u of 1024, level buckets %u/%u/%u/%u/%u/%u/%u/%u\n",
			 first, mn, mx, sent, buckets[0], buckets[1], buckets[2], buckets[3],
			 buckets[4], buckets[5], buckets[6], buckets[7]);
		pci_info(sd->pdev, "ai stamps: the page begins -%s\n", hex);
	}
	a1 = mmio_read_guarded(sd, 0x9304);
	if (a1 == 0xffffffff) {
		pci_info(sd->pdev, "ai stamps: the memory window is not answering, so the table bases cannot be read - the scan above stands alone\n");
		return;
	}

	{
		static const char *nm[2] = { "AI0", "AI1" };
		const u32 tab[2] = { SAA7160_PTAB_AI0, SAA7160_PTAB_AI1 };
		int u, n;

		pci_info(sd->pdev, "ai stamps: the page TABLES live at buffer 0x%05x (AI0) and 0x%05x (AI1); CONFIG10/11 hold those addresses, not DMA targets\n",
			 tab[0], tab[1]);
		for (u = 0; u < 2; u++) {
			char buf[480];
			int len = 0;

			for (n = 0; n < 8; n++) {
				u32 off = tab[u] + 8 * n;
				u64 e = ((u64)*(u32 *)(sd->dma_v + off + 4) << 32) |
					*(u32 *)(sd->dma_v + off);
				s64 rel = (s64)e - (s64)(sd->dma_p + sd->ai_off);
				int page = (rel >= 0 && rel < (s64)4096 * sd->ai_pages) ?
					   (int)(rel / 4096) : -1;

				len += scnprintf(buf + len, sizeof(buf) - len,
						 " [%d] 0x%08llx %s", n, e,
						 page < 0 ? "(not an AI scratch page)" : "");
				if (page >= 0)
					len += scnprintf(buf + len, sizeof(buf) - len,
							 "-> scratch page %d%s", page,
							 *(u32 *)(sd->dma_v + off) == 0 ? " (entry is zero)" : "");
				if (len + 64 >= sizeof(buf))
					break;
			}
			pci_info(sd->pdev, "ai stamps: %s table entries as the buffer holds them - %s\n",
				 nm[u], buf);
		}
	}
}
EXPORT_SYMBOL_GPL(saa7160_ai_stamp_scan);

static const char *wlog_page_summary(void)
{
	static char buf[190];
	int len = 0, i;

	for (i = 0; i < 16; i++)
		if (wlog_pages[i])
			len += scnprintf(buf + len, sizeof(buf) - len, " %04x=%u", i, wlog_pages[i]);
	if (wlog_pages_other)
		len += scnprintf(buf + len, sizeof(buf) - len, " other=%lu", wlog_pages_other);
	return buf;
}

static const char *wlog_issuer_summary(void)
{
	static char buf[96];
	int i, len = 0;

	for (i = 0; i < 128; i++)
		if (wlog_issuer[i])
			len += scnprintf(buf + len, sizeof(buf) - len, " %c=%lu", (char)i, wlog_issuer[i]);
	return buf;
}

void saa7160_wlog_dump(struct saa7160_dev *sd, const char *why)
{
	struct pci_dev *p = sd ? sd->pdev : NULL;
	int total = atomic_read(&wlog_total);
	int n, start, k;

	if (!p)
		return;
	n = total < WLOG_N ? total : WLOG_N;
	if (!n) {
		pci_info(p, "wlog: %s - the journal is empty: nothing in this module load has written to BAR0\n", why);
		return;
	}
	start = ((atomic_read(&wlog_idx) - n + 1) % WLOG_N + WLOG_N) % WLOG_N;
	pci_info(p, "wlog: %s - the last %d of %d writes since this module was loaded, oldest first\n", why, n, total);
	for (k = 0; k < n; k++) {
		struct wlog_ent *e = &wlog_ring[(start + k) % WLOG_N];

		pci_info(p, "wlog:   %4d  j=%lu  %c  %06x = %08x\n", k, e->j, e->issuer, e->off, e->val);
	}
}
EXPORT_SYMBOL(saa7160_wlog_dump);

static int mmio_guard = 1;
module_param(mmio_guard, int, 0444);
MODULE_PARM_DESC(mmio_guard, "1 (default) = time every MMIO read. A read slower than mmio_slow_ms is the completion-timeout signature behind all three host crashes (notes/07): one is enough and the damage is delayed by minutes, so the guard latches and answers every later access with 0xffffffff without touching the chip. 0 = unguarded.");
static int mmio_slow_ms = 5;
module_param(mmio_slow_ms, int, 0444);
MODULE_PARM_DESC(mmio_slow_ms, "Read duration that counts as a completion timeout. notes/07 measured the lethal read at 220 ms, so this trips two orders of magnitude earlier. A slow read that returns a real value is not latched: the lethal signature is slow AND all-ones, and a lone slow read with data is more likely a scheduling artefact than a timeout.");
static int mmio_strict;
module_param(mmio_strict, int, 0444);
MODULE_PARM_DESC(mmio_strict, "0 (default) = access outside the certified BAR0 pages is reported but allowed. 1 = refused. The certified pages are the ones the working passes touch; elsewhere in the 1 MB window is undecoded, and an undecoded offset is where a completion timeout starts.");

static int mmio_ones_report = 3;
static int mmio_ones_seen;
module_param(mmio_ones_report, int, 0444);
MODULE_PARM_DESC(mmio_ones_report, "How many times per load to report a fast all-ones read of the two liveness cells, VI mode 0x0000 and BAM status 0x8000. A read returning ffffffff inside a microsecond is an Unsupported Request and harmless to the host, unlike the slow completion timeout the guard latches on; but a function that has stopped answering reads like this too, and these are the two cells the clock block already uses to prove the window is alive. Deliberately limited to those cells: MSI enable and the GPIO page read all-ones in healthy passes, so a broader rule would cry wolf. N = reports allowed, 0 = silent. Default 3.");

static bool mmio_dead;
static u32 mmio_dead_off;
static unsigned long mmio_outside;

static const u8 mmio_page_ok[] = { 0x00, 0x01, 0x02, 0x03, 0x06, 0x07, 0x08, 0x09,
				   0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f, 0x10, 0x11,
				   0x12, 0x13, 0x14, 0x15 };

static bool mmio_page_known(u32 off)
{
	int i;

	for (i = 0; i < (int)ARRAY_SIZE(mmio_page_ok); i++)
		if ((off >> 12) == mmio_page_ok[i])
			return true;
	return false;
}

static void mmio_note_range(struct saa7160_dev *sd, u32 off, const char *what)
{
	if (mmio_page_known(off))
		return;
	mmio_outside++;
	pci_warn(sd->pdev, "mmio guard: %s of BAR0+0x%05x is outside the certified pages (such accesses this load: %lu). An undecoded offset is how a completion timeout starts; mmio_strict=1 to refuse it (notes/07, notes/40, notes/49).\n",
		 what, off, mmio_outside);
}

static u32 mmio_read_guarded(struct saa7160_dev *sd, u32 off)
{
	ktime_t t0;
	s64 us;
	u32 v;

	if (mmio_dead)
		return 0xffffffffu;
	mmio_note_range(sd, off, "read");
	t0 = ktime_get();
	v = readl(sd->mmio + off);
	us = ktime_us_delta(ktime_get(), t0);
	if ((off == 0x0000 || off == 0x8000) && v == 0xffffffffu && mmio_ones_report &&
	    mmio_ones_seen < mmio_ones_report) {
		mmio_ones_seen++;
		pci_warn(sd->pdev, "mmio guard: read of BAR0+0x%05x returned all-ones in %lld us. That is a fast Unsupported Request, not a completion timeout, so the guard does not latch on it - but a function that has stopped answering reads like this too, which is why it is named. (%d of %d reports this load)\n",
			 off, us, mmio_ones_seen, mmio_ones_report);
	}
	if (mmio_guard && us > (s64)mmio_slow_ms * 1000 && v == 0xffffffffu) {
		mmio_dead = true;
		mmio_dead_off = off;
		pci_err(sd->pdev, "mmio guard: read of BAR0+0x%05x took %lld us, a completion timeout. DO NOT probe this endpoint again: one such read is enough and the damage is delayed. Later accesses answer 0xffffffff without touching the chip until the card is power-cycled or restored by the vendor driver (notes/07, notes/592, notes/593).\n",
			off, us);
	}
	return v;
}

u32 saa7160_mmio_read(struct saa7160_dev *sd, u32 off);
EXPORT_SYMBOL_GPL(saa7160_mmio_read);
u32 saa7160_mmio_read(struct saa7160_dev *sd, u32 off)
{
	return mmio_read_guarded(sd, off);
}

static void mmio_write_guarded(struct saa7160_dev *sd, u32 off, u32 val, char issuer)
{
	if (mmio_dead) {
		pci_warn(sd->pdev, "mmio guard: refusing write of %08x to BAR0+0x%05x; the endpoint timed out at BAR0+0x%05x earlier this load and will not be poked again.\n",
			 val, off, mmio_dead_off);
		return;
	}
	mmio_note_range(sd, off, "write");
	if (mmio_strict && !mmio_page_known(off)) {
		pci_warn(sd->pdev, "mmio guard: write of %08x to BAR0+0x%05x refused, mmio_strict=1 and the page is uncertified.\n",
			 val, off);
		return;
	}
	saa7160_wlog(sd, off, val, issuer);
	writel(val, sd->mmio + off);
}

#define AW(sd, off, val) mmio_write_guarded((sd), (off), (val), 'c')

static u32 core_irq_bits[64];
static unsigned long core_irq_events;
static bool core_irq_claimed;
static int msi_alloc = 1;
module_param(msi_alloc, int, 0444);
MODULE_PARM_DESC(msi_alloc, "notes/673 cold probe. 1 (default) = allocate the one MSI vector at probe, as every working pass does. 0 = skip it, so a cold card can be read without that config-space write; no capture is possible with it off.");
static int bus_master = 1;
module_param(bus_master, int, 0444);
MODULE_PARM_DESC(bus_master, "notes/673 cold probe. 1 (default) = pci_set_master() at probe. 0 = leave bus mastering clear, so the cold chip is never told it may drive DMA; no capture is possible with it off.");
static bool core_vector;
static int core_irq = 1;
module_param(core_irq, int, 0444);
MODULE_PARM_DESC(core_irq, "C4b-i. 1 (default) = the core shares the MSI vector purely to keep a per-source event ledger by reading 0xafc0/0xafc4. No TAGACK is written and IRQ_NONE is returned, so the owning client's behaviour is unchanged. 0 = no observer.");

static irqreturn_t saa7160_core_irq(int irq, void *data)
{
	struct saa7160_dev *sd = data;
	u32 s0, s1;
	int b;

	if (!core_irq)
		return IRQ_NONE;
	s0 = mmio_read_guarded(sd, 0xafc0);
	s1 = mmio_read_guarded(sd, 0xafc4);
	if (!(s0 | s1))
		return IRQ_NONE;
	core_irq_events++;
	for (b = 0; b < 32; b++)
		if (s0 & (1u << b))
			core_irq_bits[b]++;
	for (b = 0; b < 32; b++)
		if (s1 & (1u << b))
			core_irq_bits[32 + b]++;
	return IRQ_NONE;
}

static void saa7160_core_irq_report(struct saa7160_dev *sd, const char *why)
{
	char buf[180];
	int len = 0, b, n = 0;

	for (b = 0; b < 64; b++)
		if (core_irq_bits[b]) {
			len += scnprintf(buf + len, sizeof(buf) - len, " bit%d=%u", b, core_irq_bits[b]);
			if (++n >= 8)
				break;
		}
	pci_info(sd->pdev, "core irq (%s): %lu event(s) on the shared vector, sources -%s%s\n",
		 why, core_irq_events, buf, n >= 8 ? " (first eight sources only)" : "");
}

static int ai_mmu_probe = 1;
module_param(ai_mmu_probe, int, 0444);
MODULE_PARM_DESC(ai_mmu_probe, "notes/647. 1 (default) = at probe, after the page tables are built, write the core's own AI1 table bases into 0x9304..0x9340 instead of leaving the era's values there. 0 = leave them alone.");
static int fe_ai_addr = 0;

static void saa7160_ai_targets_publish(struct saa7160_dev *sd)
{
	u32 n;

	for (n = 0; n < 8; n++) {
		dma_addr_t t = sd->dma_p + sd->ai_off + 4096ULL * n;

		AW(sd, 0x9304 + 8 * n, (u32)t);
		AW(sd, 0x9308 + 8 * n, (u32)((u64)t >> 32));
	}
	pci_info(sd->pdev, "ai targets: eight AI1 transfer addresses published at 0x9304..0x9340 - 0x%08llx, 0x%08llx and six more, +0x1000 apart; scratch runs 0x%08llx..0x%08llx\n",
		 (u64)(sd->dma_p + sd->ai_off), (u64)(sd->dma_p + sd->ai_off + 4096),
		 (u64)(sd->dma_p + sd->ai_off),
		 (u64)(sd->dma_p + sd->ai_off + 4096ULL * sd->ai_pages));
}

void saa7160_ai_arm(struct saa7160_dev *sd, unsigned int kick_ms, int tables)
{
	const u32 ctl = 0x7004, mbox = 0x818c, bufsz = 0x701c, tags = 0x8190;
	const u32 devaddr = fe_ai_addr ? (u32)(sd->dma_p + sd->ai_off) : 0x01600000;
	const u32 cgu_pcr = 0x13140, cgu_scr = 0x13030, cgu_fs1 = 0x13068, cgu_esr = 0x13210;
	const u32 fs1_after = 9, kick = 0x9030;
	int q, waited;

	mutex_lock(&sd->lock);
	saa7160_ai_targets_publish(sd);
	pci_info(sd->pdev, "ai arm: unit 1 will be addressed at %08x - %s; buffer 0x%08llx, AI scratch 0x%08llx\n",
		 devaddr,
		 fe_ai_addr ? "this load's first AI scratch page" : "the era's literal, which is not ours",
		 (u64)sd->dma_p, (u64)(sd->dma_p + sd->ai_off));

	if (tables) {
		int i;

		for (i = 0; i < 8; i++) {
			dma_addr_t a = sd->dma_p + SAA7160_PTAB_AI1 + 0x1000u * i;

			AW(sd, 0x9304 + 8 * i, (u32)a);
			AW(sd, 0x9308 + 8 * i, (u32)((u64)a >> 32));
		}
	}

	AW(sd, ctl, 0x80000000);
	AW(sd, mbox, 0x00000040);
	AW(sd, ctl + 0x08, 0);
	AW(sd, ctl, 0x30000000);
	AW(sd, ctl + 0x08, 0x00000200);
	AW(sd, ctl + 0x10, devaddr);
	AW(sd, ctl + 0x14, devaddr);
	AW(sd, ctl + 0x08, 0x80000200);
	AW(sd, ctl + 0x08, 0x00000200);
	waited = -1;
	for (q = 0; q < 8; q++) {
		if (mmio_read_guarded(sd, mbox) == 0) {
			waited = q;
			break;
		}
		msleep(25);
	}
	AW(sd, mbox, 7);
	for (q = 0; q < 8; q++)
		AW(sd, tags + q * 4, 0);
	AW(sd, cgu_pcr, 1);
	AW(sd, cgu_scr, 1);
	AW(sd, cgu_fs1, 0);
	AW(sd, cgu_esr, 1);
	AW(sd, ctl + 0x1c, 0x0000000f);
	AW(sd, kick, 0x00000007);
	msleep(kick_ms);
	AW(sd, kick, 0x00000047);
	msleep(kick_ms);
	AW(sd, ctl, 0x300000f0);
	AW(sd, ctl + 0x1c, 0x0000000f);
	AW(sd, cgu_fs1, fs1_after);
	AW(sd, cgu_esr, 0);
	AW(sd, ctl, 0x700000f0);
	AW(sd, bufsz, 0x00000400);
	AW(sd, bufsz, 0x00000100);

pci_info(sd->pdev, "ai arm: unit 1 programmed under the engine lock - mailbox settled after %d of 8 waits, ctl %08x, +0c %08x, +14 %08x, +18 %08x, 0x701c %08x, mailbox %08x, CONFIG11 %08x, AI1 table base 0x9304 = %08x (core tables at dma %pad, AI1 page cells at +0x%x)\n",
		 waited, mmio_read_guarded(sd, ctl), mmio_read_guarded(sd, ctl + 0x0c),
		 mmio_read_guarded(sd, ctl + 0x14), mmio_read_guarded(sd, ctl + 0x18),
		 mmio_read_guarded(sd, bufsz), mmio_read_guarded(sd, mbox), mmio_read_guarded(sd, kick),
		 mmio_read_guarded(sd, 0x9304), &sd->dma_p, SAA7160_PTAB_AI1);
	if (tables)
		pci_info(sd->pdev, "ai arm: AI1 table bases published - 0x9304 = %08x/%08x (want %08x from dma %pad + 0x%x), 0x933c = %08x/%08x (want the 8th pair)\n",
			 mmio_read_guarded(sd, 0x9304), mmio_read_guarded(sd, 0x9308),
			 (u32)(sd->dma_p + SAA7160_PTAB_AI1), &sd->dma_p, SAA7160_PTAB_AI1,
			 mmio_read_guarded(sd, 0x9304 + 8 * 7), mmio_read_guarded(sd, 0x9308 + 8 * 7));
	mutex_unlock(&sd->lock);
}
EXPORT_SYMBOL_GPL(saa7160_ai_arm);

void saa7160_ai_stop(struct saa7160_dev *sd)
{
	mutex_lock(&sd->lock);
	AW(sd, 0x7004, 0x80000000);
	AW(sd, 0x818c, 0x00000040);
	pci_info(sd->pdev, "ai stop: unit 1 stop beat pair issued - ctl %08x, mailbox %08x\n",
		 mmio_read_guarded(sd, 0x7004), mmio_read_guarded(sd, 0x818c));
	mutex_unlock(&sd->lock);
}
EXPORT_SYMBOL_GPL(saa7160_ai_stop);

int saa7160_ai_boot(struct saa7160_dev *sd)
{
	int n, i;

	mutex_lock(&sd->lock);

	for (i = 0; i < sd->nchildren; i++) {
		struct platform_device *c = sd->children[i];

		if (c && !strcmp(c->name, SAA7160_CHILD_VIDEO) && c->dev.driver) {
			mutex_unlock(&sd->lock);
			pci_warn(sd->pdev, "ai boot: REFUSED - a driver is bound to the '%s' child, and MMU_MODE plus vreset are not safe next to a running ring. This pass must be audio-alone.\n", SAA7160_CHILD_VIDEO);
			return -EBUSY;
		}
	}

	AW(sd, 0x9ff0, 1);
	AW(sd, 0x9000, 0x14);
	AW(sd, 0x9004, 7);
	AW(sd, 0x9008, 7);
	AW(sd, 0x0000, 0x00010000);
	for (n = 0; n < 8; n++) {
		dma_addr_t a0 = sd->dma_p + SAA7160_PTAB_CH0 + 0x2000u * n;
		dma_addr_t a1 = sd->dma_p + SAA7160_PTAB_CH1 + 0x2000u * n;

		AW(sd, 0x9044 + 8 * n, (u32)a0);
		AW(sd, 0x9048 + 8 * n, (u32)((u64)a0 >> 32));
		AW(sd, 0x9084 + 8 * n, (u32)a1);
		AW(sd, 0x9088 + 8 * n, (u32)((u64)a1 >> 32));
	}
	AW(sd, 0x902c, 7);
	AW(sd, 0x9030, 7);
	for (n = 0; n < 8; n++) {
		dma_addr_t a10 = sd->dma_p + SAA7160_PTAB_AI0 + 0x1000u * n;
		dma_addr_t a11 = sd->dma_p + SAA7160_PTAB_AI1 + 0x1000u * n;

		AW(sd, 0x92c4 + 8 * n, (u32)a10);
		AW(sd, 0x92c8 + 8 * n, (u32)((u64)a10 >> 32));
		AW(sd, 0x9304 + 8 * n, (u32)a11);
		AW(sd, 0x9308 + 8 * n, (u32)((u64)a11 >> 32));
	}
	pci_info(sd->pdev, "ai boot: the ladder's boot block replayed for an audio-only pass - MMU_MODE 0x9000 = %08x, CONFIG0/1 %08x/%08x, CONFIG10/11 %08x/%08x, 0x9304 = %08x (want %08x from dma %pad + 0x%x), 0x9044 = %08x, device 0x0000 = %08x\n",
		 mmio_read_guarded(sd, 0x9000), mmio_read_guarded(sd, 0x9004), mmio_read_guarded(sd, 0x9008),
		 mmio_read_guarded(sd, 0x902c), mmio_read_guarded(sd, 0x9030),
		 mmio_read_guarded(sd, 0x9304), (u32)(sd->dma_p + SAA7160_PTAB_AI1),
		 &sd->dma_p, SAA7160_PTAB_AI1, mmio_read_guarded(sd, 0x9044), mmio_read_guarded(sd, 0x0000));
	mutex_unlock(&sd->lock);
	return 0;
}
EXPORT_SYMBOL_GPL(saa7160_ai_boot);

static int audio_child = 1;
module_param(audio_child, int, 0444);
MODULE_PARM_DESC(audio_child, "1 (default) = offer the 'saa7160-audio' child at probe, so a loaded audio client binds. 0 = no audio child: audio stays out of the pass even if saa7160_audio.ko is already loaded, no sound card appears, and nothing on the desktop has to be restarted to remove the module again.");

static int add_child(struct saa7160_dev *sd, const char *name, int id)
{
	struct platform_device *pd;

	pd = platform_device_register_data(&sd->pdev->dev, name, id, &sd, sizeof(sd));
	if (IS_ERR(pd)) {
		pci_err(sd->pdev, "child %s not created: %ld\n", name, PTR_ERR(pd));
		return PTR_ERR(pd);
	}
	sd->children[sd->nchildren++] = pd;
	return 0;
}

static struct saa7160_dev *census_sd;

static void saa7160_clock_readout(struct saa7160_dev *sd, const char *why)
{
	static const struct { u32 off; const char *name; } cells[] = {
		{ 0x13064, "CGU FS1_11 gate (we write 0 then 8)" },
		{ 0x13068, "CGU FS1_11" },
		{ 0x13030, "CGU PCR_11 (we write 0x13140 pair partner)" },
		{ 0x13140, "CGU PCR_11 select" },
		{ 0x13210, "CGU ESR_11" },
		{ 0x1302c, "CGU PCR_10 (AI0 partner)" },
		{ 0x1313c, "CGU PCR_10 select" },
		{ 0x7014, "AI1 buffer address (device-space)" },
		{ 0x7018, "AI1 buffer address high" },
		{ 0x701c, "AI1 buffer-size cell (0x100 certified, 0x400 Windows default)" },
		{ 0x7020, "AI1 tags" },
		{ 0x601c, "AI0 buffer-size cell" },
		{ 0x0e000, "GPIO base (never written by us)" },
		{ 0x0e004, "GPIO_WR_DATA (quarantined by notes/622; the vendor read-modifies this cell)" },
		{ 0x0e008, "GPIO_WR_MODE (quarantined)" },
		{ 0x0e00c, "GPIO_OEN, certified value 0xfbec3f93 (quarantined)" },
		{ 0x9304, "AI1 transfer target 0 (low)" },
		{ 0x930c, "AI1 transfer target 1 (low)" },
		{ 0x9314, "AI1 transfer target 2 (low)" },
	};
	unsigned int i, start = 0;
	char line[260];
	int len;

	for (i = 0; i < ARRAY_SIZE(cells); i++) {
		int before;

		if (!(i % 2))
			len = scnprintf(line, sizeof(line), "clock readout (%s, read-only)%s:", why,
				    start ? " continued" : "");
		before = len;
		len += scnprintf(line + len, sizeof(line) - len, " 0x%04x %s = %08x",
				 cells[i].off, cells[i].name, mmio_read_guarded(sd, cells[i].off));
		if (len >= (int)sizeof(line) - 1) {
			len = before + scnprintf(line + before, sizeof(line) - before,
					 " 0x%04x = %08x (label dropped, notes/655)",
					 cells[i].off, mmio_read_guarded(sd, cells[i].off));
		}
		if (i % 2 == 1 || i == ARRAY_SIZE(cells) - 1) {
			pci_info(sd->pdev, "%s\n", line);
			start = i + 1;
		}
	}
}

static int census_set(const char *val, const struct kernel_param *kp)
{
	struct saa7160_dev *sd = census_sd;
	if (sd)
		saa7160_clock_readout(sd, "census knob");
	u16 ven = 0xffff;
	int n, ret = kstrtoint(val, 10, &n), dead;

	if (ret)
		return ret;
	if (!sd)
		return -ENODEV;
	pci_read_config_word(sd->pdev, PCI_VENDOR_ID, &ven);
	if (ven == 0xffff || ven == 0x0000) {
		pci_err(sd->pdev, "census: config space reads vendor %04x - the endpoint is gone, no MMIO read is attempted. The journal says what this module load asked of it.\n", ven);
		saa7160_wlog_dump(sd, "census found the endpoint gone");
		return -ENXIO;
	}
	dead = (mmio_read_guarded(sd, 0x0000) == 0xffffffff && mmio_read_guarded(sd, 0x8000) == 0xffffffff);
	pci_info(sd->pdev, "census: config alive (vendor %04x, power state %d); BAR0 - 0x0000 = %08x, 0x8000 = %08x, 0x0fe0 = %08x, 0x9004 = %08x, 0x9008 = %08x, 0x7004 = %08x, 0x818c = %08x, 0x9304 = %08x - %s\n",
		 ven, sd->pdev->current_state,
		 mmio_read_guarded(sd, 0x0000), mmio_read_guarded(sd, 0x8000), mmio_read_guarded(sd, 0x8000 + 0x0fe0 - 0x8000),
		 mmio_read_guarded(sd, 0x9004), mmio_read_guarded(sd, 0x9008), mmio_read_guarded(sd, 0x7004),
		 mmio_read_guarded(sd, 0x818c), mmio_read_guarded(sd, 0x9304),
		 dead ? "THE WINDOW IS DEAD while config space is alive" : "the window answers");
	saa7160_wlog_dump(sd, "census");
	return 0;
}

static int census_get(char *buf, const struct kernel_param *kp)
{
	return sprintf(buf, "0\n");
}

module_param_call(census, census_set, census_get, NULL, 0644);
MODULE_PARM_DESC(census, "write 1: the core reads the endpoint once and reports - config vendor id, power state, eight MMIO cells, whether the window answers, and the write journal. Reads only: no beat, no reset. Use it to time how long the card stays on the bus once Linux has touched it.");

static int clock;
module_param(clock, int, 0444);
MODULE_PARM_DESC(clock, "1: at probe the core issues the era's DCS and CGU clock bring-up (20 writes, journalled) and nothing else, then re-reads the window. Diagnostic of the keep-alive hypothesis; not a capture path. notes/596.");

static int clock_pages = 1;
module_param(clock_pages, int, 0444);
MODULE_PARM_DESC(clock_pages, "0 = do NOT issue the GPIO/FGPI page soft resets 0x0eff0 = 1 and 0x0fff0 = 1 in the clock=1 prefix. Ingredient B. notes/602.");
static int clock_pw = 1;
module_param(clock_pw, int, 0444);
MODULE_PARM_DESC(clock_pw, "0 = do NOT issue 0x00ff4 = 0 (VIP_POWER_DOWN power-up) in the clock=1 prefix. Ingredient C. notes/602.");
static int clock_dcs = 1;
module_param(clock_dcs, int, 0444);
MODULE_PARM_DESC(clock_dcs, "0 = do NOT arm the DCS internal-bus timeout logger (0x14000 = 0x16, 0x14fe8 = 3) in the clock=1 prefix. Ingredient D - the beat the era armed only after every clock was up, where our ladder has always armed it first. notes/602.");

static void saa7160_clock_bringup(struct saa7160_dev *sd)
{

	static const u32 clkrun[] = { 0x130f8, 0x130ec, 0x130f0, 0x130f4, 0x13118,
		0x13120, 0x130fc, 0x1310c, 0x13104, 0x13114 };
	size_t i;

	for (i = 0; i < ARRAY_SIZE(clkrun); i++)
		AW(sd, clkrun[i], 1);
	for (i = 0; i < 8; i++) {
		AW(sd, 0x13124 + 4 * i, 1);
		AW(sd, 0x13014 + 4 * i, 1);
		AW(sd, 0x1304c + 4 * i, 0);
		AW(sd, 0x131f4 + 4 * i, 1);
	}
	pci_info(sd->pdev, "clock: the vendor's clock block issued - ten CLKRUN cells = 1, CGU PCR 0x13124..0x13140 = 1, SCR 0x13014..0x13030 = 1, FS1 0x1304c..0x13068 = 0, ESR 0x131f4..0x13210 = 1 (42 writes); now the vendor's 10 ms wait\n");
	msleep(10);
	if (clock_pages) {
		AW(sd, 0x0eff0, 1);
		AW(sd, 0x0fff0, 1);
	}
	if (clock_pw)
		AW(sd, 0x00ff4, 0);
	if (clock_dcs) {
		AW(sd, 0x14000, 0x00000016);
		AW(sd, 0x14fe8, 0x00000003);
	}
	pci_info(sd->pdev, "clock: the tail - page resets 0x0eff0/0x0fff0 %s, VIP_POWER_DOWN power-up %s, DCS timeout logger %s. Writes issued: %d of a possible 47 (A clock cells 42, B page resets 2, C power-up 1, D dcs 2).\n",
		 clock_pages ? "yes" : "NO", clock_pw ? "yes" : "NO", clock_dcs ? "yes" : "NO",
		 42 + 2 * !!clock_pages + !!clock_pw + 2 * !!clock_dcs);
	pci_info(sd->pdev, "clock: read-back - 0x1304c = %08x, 0x131f4 = %08x, 0x130ec = %08x, 0x13124 = %08x, 0x00f4 = %08x, 0x0fe0 = %08x, 0x14fe0 = %08x\n",
		 mmio_read_guarded(sd, 0x1304c), mmio_read_guarded(sd, 0x131f4), mmio_read_guarded(sd, 0x130ec),
		 mmio_read_guarded(sd, 0x13124), mmio_read_guarded(sd, 0x00ff4), mmio_read_guarded(sd, 0x0fe0),
		 mmio_read_guarded(sd, 0x14fe0));
}

static int hwinit;
module_param(hwinit, int, 0444);
MODULE_PARM_DESC(hwinit, "1 = issue the soft-reset set that SA7160_HwInitialize (FUN_00064ad0) owns and our bring-up has never done: the GPIO and FGPI page resets, the two-round MSI quiesce mirror, the DCS timeout logger, then MSI_SW_RST, MMU_SW_RST, BAM_SW_RST, the MMU config cells and the VI reset beat. Every one is an MMIO write on a certified page; the vendor owns no reset by any other route (notes/597). 2 adds the I2C engine bring-up and stuck-engine cure that sits between the page resets and the MSI init (P:50505-50577) - note the vendor services only the engines at 0xb00c and 0xc00c and stops the block if a verify fails. Issued after the clock prefix and before the MSI vector allocation, which is the vendor order. Default 0 = today's behaviour.");

int saa7160_i2c_heal(struct saa7160_dev *sd);
EXPORT_SYMBOL_GPL(saa7160_i2c_heal);
int saa7160_i2c_heal(struct saa7160_dev *sd)
{
	u32 cmd;
	int rc = 0;

	for (cmd = 0xb00c; cmd < 0xd00c; cmd += 0x1000) {
		u32 st = cmd - 4;
		int i;

		for (i = 0; i < 100; i++) {
			if ((mmio_read_guarded(sd, st) & 0xf) == 0xd)
				break;
			udelay(10);
		}
		AW(sd, cmd, 0xcc);
		AW(sd, cmd + 0xfcc, 0x1fff);
		AW(sd, cmd + 0xfdc, 0x1fff);
		AW(sd, cmd, 0xc1);
		for (i = 0; i < 100; i++) {
			if (mmio_read_guarded(sd, cmd) == 0xc0)
				break;
			udelay(10);
		}
		if (mmio_read_guarded(sd, cmd) != 0xc0) {
			pci_warn(sd->pdev, "i2c engine 0x%04x: the command cell never read back 0xc0. HwInitialize abandons the whole block here, so this driver stops too (P:50529-50533).\n", cmd);
			rc = -EIO;
			continue;
		}
		if (!(mmio_read_guarded(sd, st) & 8)) {
			AW(sd, cmd, 0xc0);
			udelay(10);
			for (i = 0; i < 9; i++) {
				AW(sd, cmd, 0x40);
				udelay(10);
				AW(sd, cmd, 0xc0);
				udelay(10);
			}
		}
		AW(sd, cmd + 4, 0x104);
		AW(sd, cmd + 8, 0x151);
		AW(sd, cmd + 0x1c, 0xc0);
		AW(sd, cmd + 0xfcc, 0x1fff);
		AW(sd, cmd + 0xfdc, 0x1fff);
		AW(sd, cmd + 0xfd0, 199);
		if (mmio_read_guarded(sd, cmd + 0xfd8) != 199 ||
		    (mmio_read_guarded(sd, st) & 0xf) != 0xd) {
			pci_warn(sd->pdev, "i2c engine 0x%04x: read-back verify failed, timeout cell reads %08x and status %02x. HwInitialize abandons the block at this point (P:50570-50575).\n",
				 cmd, mmio_read_guarded(sd, cmd + 0xfd8),
				 mmio_read_guarded(sd, st) & 0xff);
			rc = -EIO;
			continue;
		}
		pci_info(sd->pdev, "i2c engine 0x%04x: status %02x, command cell %08x, timeout cell %u - the engine is in the state HwInitialize leaves it in.\n",
			 cmd, mmio_read_guarded(sd, st) & 0xff,
			 mmio_read_guarded(sd, cmd), mmio_read_guarded(sd, cmd + 0xfd8));
	}
	return rc;
}

static void saa7160_hwinit(struct saa7160_dev *sd)
{
	u32 l, h, wc, wp;
	int i;

	if (!hwinit)
		return;
	if (!clock) {
		pci_warn(sd->pdev, "hwinit=%d was requested but clock=0, so nothing is issued. The reset set is specified to follow the clock bring-up, and MMIO into an unclocked chip is the class of access that ends with the window answering all-ones for the rest of the boot. Two passes were lost to exactly this silence; saying so out loud is cheaper.\n",
			 hwinit);
		return;
	}
	AW(sd, 0xeff0, 1);
	AW(sd, 0xfff0, 1);
	if (hwinit >= 2)
		saa7160_i2c_heal(sd);
	for (i = 0; i < 2; i++) {
		l = mmio_read_guarded(sd, 0xafd8);
		h = mmio_read_guarded(sd, 0xafdc);
		wc = mmio_read_guarded(sd, 0xafc0);
		wp = mmio_read_guarded(sd, 0xafc4);
		if (wc)
			AW(sd, 0xafb8, wc);
		if (wp)
			AW(sd, 0xafcc, wp);
		if (l)
			AW(sd, 0xafe0, l);
		if (h)
			AW(sd, 0xafe4, h);
		msleep(5);
	}
	AW(sd, 0x14000, 0x16);
	AW(sd, 0xaff0, 1);
	AW(sd, 0x9ff0, 1);
	AW(sd, 0x8ff0, 1);
	AW(sd, 0x9000, 0x14);
	AW(sd, 0x0000, 0x00010000);
	AW(sd, 0x9004, 7);
	AW(sd, 0x9008, 7);
	pci_info(sd->pdev, "hwinit: the HwInitialize soft-reset set issued (P:50499-50647) - page resets 0xeff0 and 0xfff0, the two-round MSI quiesce mirror into 0xafb8 and 0xafcc, 0x14000 = 0x16, the MSI, MMU and BAM soft resets, 0x9000 = 0x14, the VI beat 0x0000 = 0x00010000, 0x9004 and 0x9008 = 7. The MMU and BAM soft resets leave those blocks empty; the client ladder reprograms them next, which is the vendor order.\n");
}

static int fe;
module_param(fe, int, 0444);
MODULE_PARM_DESC(fe, "1: at probe, after the clock prefix, the core also issues the front-end block the audio path needs (notes/605): GREG routing, GPIO output enables, BAM channels 10 and 11, the CGU FS1_11 audio clock gate and the two AI unit setups. Sub-switches fe_gpio, fe_greg, fe_bam, fe_clk, fe_ai, fe_msi. Default 0.");

module_param(fe_ai_addr, int, 0444);
MODULE_PARM_DESC(fe_ai_addr, "notes/614: 1 = the AI units' buffer-address cells 0x6014/0x6018 and 0x7014/0x7018 hold this load's dma_p + AI scratch, not the era's literal addresses from inside the era driver's own allocation.");

static int fe_gpio = 1, fe_greg = 1, fe_bam = 1, fe_clk = 1, fe_ai = 1, fe_msi = 1;
module_param(fe_gpio, int, 0444);
MODULE_PARM_DESC(fe_gpio, "0 = skip GPIO_WR_MODE/WR_DATA/OEN (0x0e008, 0x0e004, 0x0e00c = 0xfbec3f93) in the fe block.");
module_param(fe_greg, int, 0444);
MODULE_PARM_DESC(fe_greg, "0 = skip the GREG routing cells (0x12010 VI_CTRL, 0x12014 FGPI_CTRL, 0x12028 VIDEO_IN_CTRL, 0x1200c SUBSYS_CONFIG) in the fe block.");
module_param(fe_bam, int, 0444);
MODULE_PARM_DESC(fe_bam, "0 = skip the two BAM audio channels - 0x8168 and its 8 slots (ch10), 0x818c and its 8 slots (ch11) - in the fe block.");
module_param(fe_clk, int, 0444);
MODULE_PARM_DESC(fe_clk, "0 = skip the audio clock gate: CGU FS1_11 0x13064 = 0 then = 8, and 0x13030 = 1, in the fe block. This is the audio domain's own clock enable.");
module_param(fe_ai, int, 0444);
MODULE_PARM_DESC(fe_ai, "0 = skip the two AI unit setups (unit 0 at 0x6004.., unit 1 at 0x7004..) that replay_unit programs, START included, in the fe block.");
module_param(fe_msi, int, 0444);
MODULE_PARM_DESC(fe_msi, "0 = skip the MSI source enables replay_unit ends with - 0xafe8 = 1 (TAGACK_VI0_0) and 0xafec = 0x00060000.");

static void saa7160_fe_bringup(struct saa7160_dev *sd)
{
	u32 ai0_addr, ai1_addr;

	int i, n = 0;

	if (fe_gpio) {
		AW(sd, 0x0e008, 0x00000000);
		AW(sd, 0x0e004, 0x00000000);
		AW(sd, 0x0e00c, 0xfbec3f93);
		n += 3;
	}
	if (fe_greg) {
		AW(sd, 0x12010, 0x06080f8c);
		AW(sd, 0x12014, 0x00000321);
		AW(sd, 0x12028, 0x00000000);
		AW(sd, 0x1200c, 0x00000c00);
		n += 4;
	}
	AW(sd, 0x13014, 1);
	n++;
	if (fe_bam) {
		AW(sd, 0x8168, 0x00000040); mdelay(5);
		AW(sd, 0x8168, 0x00000007);
		for (i = 0; i < 8; i++)
			AW(sd, 0x816c + 4 * i, 0);
		n += 10;
	}
	if (fe_clk) {
		AW(sd, 0x13064, 0x00000000); mdelay(10);
		n++;
	}
	if (fe_ai) {
		ai0_addr = (u32)(sd->dma_p + sd->ai_off + 4096u * (sd->ai_pages / 2));
		ai1_addr = (u32)(sd->dma_p + sd->ai_off);
		AW(sd, 0x6004, 0x80000000);
		AW(sd, 0x601c, 0x00000000);
		AW(sd, 0x6008, 0x00000000);
		AW(sd, 0x6004, 0x30000000);
		AW(sd, 0x600c, 0x00000200);
		AW(sd, 0x6014, fe_ai_addr ? ai0_addr : 0x01400000);
		AW(sd, 0x6018, fe_ai_addr ? ai0_addr : 0x01400000);
		AW(sd, 0x6020, 0x0000000f);
		AW(sd, 0x6004, 0x300000f0); mdelay(10);
		n += 9;
	}
	if (fe_clk) {
		AW(sd, 0x13064, 0x00000008); mdelay(10);
		AW(sd, 0x13030, 1);
		n += 2;
	}
	if (fe_bam) {
		AW(sd, 0x818c, 0x00000040); mdelay(5);
		AW(sd, 0x818c, 0x00000007);
		for (i = 0; i < 8; i++)
			AW(sd, 0x8190 + 4 * i, 0);
		n += 10;
	}
	if (fe_ai) {
		AW(sd, 0x7004, 0x80000000);
		AW(sd, 0x701c, 0x00000000);
		AW(sd, 0x7008, 0x00000000);
		AW(sd, 0x7004, 0x30000000);
		AW(sd, 0x700c, 0x00000200);
		AW(sd, 0x7014, fe_ai_addr ? ai1_addr : 0x01600000);
		AW(sd, 0x7018, fe_ai_addr ? ai1_addr : 0x01600000);
		AW(sd, 0x7020, 0x0000000f);
		AW(sd, 0x7004, 0x300000f0); mdelay(5);
		AW(sd, 0x7004, 0x400000f0);
		n += 10;
	}
	if (fe_msi) {
		AW(sd, 0x0afe8, 0x00000001);
		AW(sd, 0x0afec, 0x00060000);
n += 2;
	}
	pci_info(sd->pdev, "fe: the AI units are aimed at %s - unit 0 buffer cells 0x6014/0x6018 = %08x, unit 1 buffer cells 0x7014/0x7018 = %08x; this load's buffer is 0x%08llx and its AI scratch runs 0x%08llx..0x%08llx\n",
		 fe_ai_addr ? "this load's coherent buffer" : "the era's literal addresses, which belong to no allocation of ours",
		 ai0_addr, ai1_addr, (u64)sd->dma_p, (u64)(sd->dma_p + sd->ai_off),
		 (u64)(sd->dma_p + sd->ai_off + 4096ULL * sd->ai_pages));
	pci_info(sd->pdev, "fe: the front-end block issued - gpio %s, greg %s, bam ch10/ch11 %s, FS1_11 audio clock %s, AI unit setups %s, msi enables %s; %d writes, all journalled. This is what the audio-alone pass of notes/605 was missing.\n",
		 fe_gpio ? "yes" : "NO", fe_greg ? "yes" : "NO", fe_bam ? "yes" : "NO",
		 fe_clk ? "yes" : "NO", fe_ai ? "yes" : "NO", fe_msi ? "yes" : "NO", n);
	pci_info(sd->pdev, "fe: read-back after the block - 0x13064 FS1_11 = %08x, 0x8168 = %08x, 0x818c = %08x, 0x6004 = %08x, 0x7004 = %08x, 0x1200c = %08x, 0x0e00c = %08x\n",
		 mmio_read_guarded(sd, 0x13064), mmio_read_guarded(sd, 0x8168), mmio_read_guarded(sd, 0x818c),
		 mmio_read_guarded(sd, 0x6004), mmio_read_guarded(sd, 0x7004), mmio_read_guarded(sd, 0x1200c),
		 mmio_read_guarded(sd, 0x0e00c));
}

static int cold_cell_scan;
module_param(cold_cell_scan, int, 0444);
MODULE_PARM_DESC(cold_cell_scan, "notes/675 cold-card experiment, 0 (default) = off. 1 = at probe, read one suspect cell at a time with a CGU canary after each, naming the read that closes a cold card's register window. The card will not survive the scan.");

static void saa7160_cold_cell_scan(struct saa7160_dev *sd)
{
	static const struct { u32 off; const char *name; } cells[] = {
		{ 0x8168, "VI0 BAM mailbox" },
		{ 0x902c, "MMU_DMA_CONFIG10" },
		{ 0x9030, "MMU_DMA_CONFIG11" },
		{ 0x9304, "AI1 table base" },
		{ 0x0afc0, "MSI STATUS_L" },
		{ 0x0afe0, "MSI ENA_CLR_L" },
		{ 0x0e00c, "GPIO_OEN" },
		{ 0x0e004, "GPIO_WR_DATA (the vendor read-modifies this one)" },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(cells); i++) {
		pci_info(sd->pdev, "cell scan %d: read 0x%04x (%s) = %08x | canary 0x13064 = %08x, 0x13068 = %08x, 0x0000 = %08x\n",
			 i, cells[i].off, cells[i].name, mmio_read_guarded(sd, cells[i].off),
			 mmio_read_guarded(sd, 0x13064), mmio_read_guarded(sd, 0x13068),
			 mmio_read_guarded(sd, 0x0000));
		if (mmio_read_guarded(sd, 0x13068) == 0xffffffffu) {
			pci_info(sd->pdev, "cell scan: the canary died after reading cell %d (0x%04x, %s). Stopping - the next read cannot be attributed.\n",
				 i, cells[i].off, cells[i].name);
			return;
		}
	}
	pci_info(sd->pdev, "cell scan: none of these reads closed the window; the canary is still answering at the end.\n");
}

static void saa7160_cgu_only(struct saa7160_dev *sd, const char *why)
{
	pci_info(sd->pdev, "cgu (%s): 0x0000 = %08x, 0x8000 = %08x, 0x13064 gate = %08x, 0x13068 FS1_11 = %08x\n",
		 why, mmio_read_guarded(sd, 0x0000), mmio_read_guarded(sd, 0x8000),
		 mmio_read_guarded(sd, 0x13064), mmio_read_guarded(sd, 0x13068));
}

static void saa7160_probe_state(struct saa7160_dev *sd, const char *why, int record)
{
{
		u32 fs1 = mmio_read_guarded(sd, 0x13068), fs1g = mmio_read_guarded(sd, 0x13064);
		u32 enal = mmio_read_guarded(sd, 0x0afe0), stl = mmio_read_guarded(sd, 0x0afc0);
		u32 oen = mmio_read_guarded(sd, 0x0e00c), wdata = mmio_read_guarded(sd, 0x0e004);
		u32 cfg10 = mmio_read_guarded(sd, 0x902c), cfg11 = mmio_read_guarded(sd, 0x9030);
		u32 tab = mmio_read_guarded(sd, 0x9304), mbx = mmio_read_guarded(sd, 0x8168);

		int hot = (wdata == 0x0002c048u) || (fs1 == 9) || (oen == 0xfbec3f93u);

		int at_reset = (oen == 0xfcffffffu) && (wdata == 0u);

		pci_info(sd->pdev, "probe state (%s): %s - MMU cfg10/11 = %08x/%08x, AI1 table 0x9304 = %08x, CGU FS1_11 = %08x (gate %08x), MSI ENA_L = %08x STATUS_L = %08x, GPIO OEN = %08x WR_DATA = %08x, VI0 mailbox 0x8168 = %08x\n",
			 why,
			 at_reset ? "AT RESET DEFAULTS on the GPIO page (0xe00c = fcffffff and 0xe004 = 0 are the vendor's documented power-on pair): this chip has been without power, so the MMU cells below say nothing about a previous bring-up"
			 : hot ? "SEEDED by an earlier bring-up (vendor or our own load): sticky state present"
			     : "COLD - no telltale of a previous bring-up; this pass tests self-sufficiency",
			 cfg10, cfg11, tab, fs1, fs1g, enal, stl, oen, wdata, mbx);
		if (record)
			sd->probe_was_cold = !hot;
	}
}

static int saa7160_core_probe(struct pci_dev *p, const struct pci_device_id *id)
{
	struct saa7160_dev *sd;
	int ret;

	(void)id;
	sd = devm_kzalloc(&p->dev, sizeof(*sd), GFP_KERNEL);
	if (!sd)
		return -ENOMEM;
	sd->pdev = p;
	mutex_init(&sd->lock);

	if (p->current_state != PCI_D0)
		pci_info(p, "power: the device arrived in power state %d (0 = D0, 4 = D3cold); the enable below asks for D0\n",
			 p->current_state);
	ret = pcim_enable_device(p);
	if (ret) {
		pci_err(p, "enable failed (%d) with the device in power state %d\n", ret, p->current_state);
		return ret;
	}
	{
		u16 ven = 0xffff;

		pci_read_config_word(p, PCI_VENDOR_ID, &ven);
		if (ven == 0xffff || ven == 0x0000) {
			pci_err(p, "config space reads back %04x with the device in power state %d: the card is sitting in D3cold and the firmware will not wake it. The reset that clears this is a cold boot - power off, mains off for about fifteen seconds - not a warm reboot. The -EINVAL you would otherwise see next at MSI allocation is this, wearing a different hat.\n",
				 ven, p->current_state);
			return -ENODEV;
		}
	}

	ret = pcim_iomap_regions(p, 1 << 0, DRV_NAME);
	if (ret) {
		pci_err(p, "BAR0 could not be requested/mapped by the core: %d\n", ret);
		return ret;
	}
	sd->mmio = pcim_iomap_table(p)[0];
	sd->bar0_len = (unsigned long)pci_resource_len(p, 0);

	{
		u32 pm_lo = mmio_read_guarded(sd, 0x0000);
		u32 pm_hi = mmio_read_guarded(sd, 0x8000);
		u16 ven = 0xffff;

		if (pm_lo == 0xffffffff && pm_hi == 0xffffffff) {
			pci_read_config_word(p, PCI_VENDOR_ID, &ven);
			pci_err(p, "BAR0 at %pa reads all-ones (0x0000 = %08x, 0x8000 = %08x) while config space reports vendor %04x and power state %d: the memory window is not being answered, so the card has left the bus or is powered down around its own endpoint. Nothing downstream of this line can report a card value. The reset for this state is a full power-off with a long drain - mains off, power button held thirty seconds, two minutes to settle - and then reseating the card; a reboot does not do it.\n",
				 &(struct resource){ .start = pci_resource_start(p, 0) }.start, pm_lo, pm_hi, ven, p->current_state);
			saa7160_wlog_dump(sd, "BAR0 unanswering at probe");
			return -ENODEV;
		}
		census_sd = sd;
		pci_info(p, "power: BAR0 at 0x%08llx answers - 0x0000 = %08x, 0x8000 = %08x (power state %d)\n",
			 pci_resource_start(p, 0), pm_lo, pm_hi, p->current_state);
	}

	saa7160_cgu_only(sd, "safe ranges only, before any clock write");

	if (dma_set_mask_and_coherent(&p->dev, DMA_BIT_MASK(64)))
		pci_warn(p, "64-bit coherent DMA mask refused\n");
	sd->dma_sz = (size_t)SAA7160_DMA_KB * 1024;
	sd->dma_v = dmam_alloc_coherent(&p->dev, sd->dma_sz, &sd->dma_p, GFP_KERNEL);
	if (!sd->dma_v) {
		pci_err(p, "cannot allocate the %u KiB coherent buffer\n", SAA7160_DMA_KB);
		return -ENOMEM;
	}
	memset(sd->dma_v, FILL_BYTE, sd->dma_sz);

	sd->vi_off = SAA7160_DATA_OFF;
	sd->vi_pages = SAA7160_VI_PAGES;
	sd->ai_off = SAA7160_AI_OFF;
	sd->ai_pages = SAA7160_AI_PAGES;

	{
		unsigned int pg;

		for (pg = 0; pg < sd->ai_pages; pg++) {
			u8 *q = sd->dma_v + sd->ai_off + (size_t)pg * 4096;
			u32 v = pg;

			memcpy(q, &v, 4);
		}
		pci_info(p, "fill: %u AI scratch pages at 0x%05x stamped with their page index; the fill byte is 0x%02x elsewhere, and a live page is one whose first word is NOT its own index\n",
			 sd->ai_pages, sd->ai_off, FILL_BYTE);

	saa7160_dma_map_build(sd);
	pci_info(p, "map: the VI and AI page tables built at probe - %u VI pages from 0x%05x, %u AI pages from 0x%05x, tables at 0x%05x/0x%05x and 0x%05x/0x%05x, host RAM only and no MMIO write\n",
		 sd->vi_pages, sd->vi_off, sd->ai_pages, sd->ai_off,
		 SAA7160_PTAB_CH0, SAA7160_PTAB_CH1, SAA7160_PTAB_AI0, SAA7160_PTAB_AI1);
	}
	{
		unsigned long vi_end  = (unsigned long)sd->vi_off + 4096UL * sd->vi_pages;
		unsigned long ai_end  = (unsigned long)sd->ai_off + 4096UL * sd->ai_pages;
		unsigned long tab_end = (unsigned long)SAA7160_PTAB_AI1 + 8UL * 0x1000;
		dma_addr_t vi_lo = sd->dma_p + sd->vi_off;
		dma_addr_t vi_hi = sd->dma_p + sd->vi_off + 4096ULL * (sd->vi_pages - 1) + 4095;
		dma_addr_t ai_lo = sd->dma_p + sd->ai_off;
		dma_addr_t ai_hi = sd->dma_p + sd->ai_off + 4096ULL * (sd->ai_pages - 1) + 4095;

		unsigned long vid_tab_end = (unsigned long)SAA7160_PTAB_CH1 + 8UL * 0x2000;

		if (vi_end > sd->dma_sz || ai_end > sd->dma_sz || tab_end > sd->dma_sz ||
		    vid_tab_end > sd->vi_off || SAA7160_PTAB_CH1 < SAA7160_PTAB_CH0 + 8UL * 0x2000 ||
		    sd->ai_off >= SAA7160_PTAB_AI0 || sd->vi_off >= SAA7160_AI_OFF) {
			pci_err(p, "map refused: VI 0x%lx-0x%lx, AI 0x%lx-0x%lx, audio tables end 0x%lx, video tables end 0x%lx, buffer %zu bytes\n",
				(unsigned long)sd->vi_off, vi_end, (unsigned long)sd->ai_off, ai_end,
				tab_end, vid_tab_end, sd->dma_sz);
			return -EOVERFLOW;
		}
		pci_info(p, "map: VI payload bus %pad..%pad (%u pages), AI pages bus %pad..%pad (%u pages), page tables at 0x%05x/0x%05x/0x%05x/0x%05x, sentinel 0x%02x\n",
			 &vi_lo, &vi_hi, sd->vi_pages, &ai_lo, &ai_hi, sd->ai_pages,
			 SAA7160_PTAB_CH0, SAA7160_PTAB_CH1, SAA7160_PTAB_AI0, SAA7160_PTAB_AI1,
			 FILL_BYTE);
	}

	if (clock) {
		saa7160_clock_bringup(sd);
		if (mmio_read_guarded(sd, 0x0000) == 0xffffffff && mmio_read_guarded(sd, 0x8000) == 0xffffffff) {
			pci_err(p, "clock: the memory window is dead immediately after the clock block. The journal below names the beat that was last, in case the block is what this endpoint does not survive rather than what keeps it alive.\n");
			saa7160_wlog_dump(sd, "clock bring-up found the endpoint gone");
		}
	}
	saa7160_hwinit(sd);

	saa7160_probe_state(sd, "after the clock bring-up", 1);
	saa7160_cgu_only(sd, "after the clock bring-up");
	if (cold_cell_scan)
		saa7160_cold_cell_scan(sd);
	if (ai_mmu_probe)
		saa7160_ai_targets_publish(sd);

	if (fe) {
		saa7160_fe_bringup(sd);
		if (mmio_read_guarded(sd, 0x0000) == 0xffffffff && mmio_read_guarded(sd, 0x8000) == 0xffffffff) {
			pci_err(p, "fe: the memory window is dead immediately after the front-end block; the journal names the beat that was last.\n");
			saa7160_wlog_dump(sd, "front-end bring-up found the endpoint gone");
		}
	}

	{
		unsigned int fe_n;
		const struct saa7160_fe_op *fe_t = saa7160_fe_c650(&fe_n);

		pci_info(p, "fe: c650 payload owned by the core: %u writes for subsys 0x17, entry0 {%02x %02x %02x}, tail {%02x %02x %02x} then {%02x %02x %02x} (the crossbar-5 strobe pair, notes/540 s25)\n",
			 fe_n, fe_t[0].sla, fe_t[0].reg, fe_t[0].val,
			 fe_t[fe_n - 2].sla, fe_t[fe_n - 2].reg, fe_t[fe_n - 2].val,
			 fe_t[fe_n - 1].sla, fe_t[fe_n - 1].reg, fe_t[fe_n - 1].val);
	}

	if (msi_alloc) {
		ret = pci_alloc_irq_vectors(p, 1, 1, PCI_IRQ_MSI | PCI_IRQ_MSIX);
		if (ret < 0) {
			pci_err(p, "MSI vector allocation failed (%d) with the device in power state %d: the completion service cannot run without a vector\n",
				ret, p->current_state);
			return ret;
		}
		core_vector = true;
	} else {
		pci_info(p, "cold probe: the MSI vector is NOT allocated (msi_alloc=0). No capture is possible this way; the pass asks only whether the endpoint stays answering without it.\n");
	}
	if (bus_master) {
		pci_set_master(p);
	} else {
		pci_info(p, "cold probe: bus mastering left clear (bus_master=0). No DMA can run; this pass asks only whether the register window survives without the enable.\n");
	}

	saa7160_cgu_only(sd, "after the config step (or the gated skip of it)");
	saa7160_probe_state(sd, "after config (MSI vector + bus master)", 0);

	pci_set_drvdata(p, sd);
	saa7160_cgu_only(sd, "after the children were added");
	saa7160_probe_state(sd, "after children added", 0);
	pci_info(p, "core: BAR0 @ %pa, subsys %04x:%04x; children 'saa7160-video', 'saa7160-audio'\n",
		 &p->resource[0].start, p->subsystem_vendor, p->subsystem_device);

	if (core_irq && core_vector) {
		if (request_irq(pci_irq_vector(p, 0), saa7160_core_irq, IRQF_SHARED, "saa7160-core", sd))
			pci_warn(p, "core irq: cannot share the MSI vector - the per-source ledger stays off this load\n");
		else {
			core_irq_claimed = true;
			pci_info(p, "core irq: sharing the MSI vector as an observer only - 0xafc0/0xafc4 read, no TAGACK written, IRQ_NONE returned, so the client that owns the interrupt is untouched\n");
		}
	}
	add_child(sd, SAA7160_CHILD_VIDEO, 0);
	if (audio_child) {
		add_child(sd, SAA7160_CHILD_AUDIO, 1);
	} else {
		pci_info(p, "core: audio_child=0, no '%s' child offered - a loaded audio client has nothing to bind to\n",
			 SAA7160_CHILD_AUDIO);
	}
	return 0;
}

static void saa7160_core_remove(struct pci_dev *p)
{
	struct saa7160_dev *sd = pci_get_drvdata(p);
	int i;

	saa7160_probe_state(sd, "core unload", 0);

	census_sd = NULL;

	{
		int total = atomic_read(&wlog_total);
		int last = ((atomic_read(&wlog_idx)) % WLOG_N + WLOG_N) % WLOG_N;

		pci_info(p, "wlog: unload summary - %d write(s) journalled this module load, by issuer:%s; by page:%s; last was %c %06x = %08x at j=%lu. The full ring prints on its own if anything ever finds BAR0 unanswering.\n",
			 total, wlog_issuer_summary(), wlog_page_summary(), wlog_ring[last].issuer, wlog_ring[last].off,
			 wlog_ring[last].val, wlog_ring[last].j);
	}

	saa7160_ai_stamp_scan(sd, "core unload");

	for (i = sd->nchildren - 1; i >= 0; i--)
		platform_device_unregister(sd->children[i]);

	saa7160_clock_readout(sd, "core unload");
	if (core_irq_claimed) {
		saa7160_core_irq_report(sd, "core unload");
		free_irq(pci_irq_vector(p, 0), sd);
		core_irq_claimed = false;
	}
	pci_free_irq_vectors(p);
	pci_clear_master(p);
}

static void saa7160_core_shutdown(struct pci_dev *p)
{
	struct saa7160_dev *sd = pci_get_drvdata(p);

	if (!sd || !sd->mmio)
		return;
	AW(sd, 0xafe0, 0xffffffffu);
	AW(sd, 0xafe4, 0xffffffffu);
	pci_info(p, "shutdown: MSI sources masked (0xafe0/0xafe4 = ffffffff) on the power-off path. Bounded deliberately: this is not the unload path.\n");
}

static struct pci_driver saa7160_core_driver = {
	.name		= DRV_NAME,
	.id_table	= saa7160_ids,
	.probe		= saa7160_core_probe,
	.remove		= saa7160_core_remove,
	.shutdown		= saa7160_core_shutdown,
};

module_pci_driver(saa7160_core_driver);

MODULE_DESCRIPTION("SAA7160 capture card core device owner (Model C)");
MODULE_LICENSE("GPL");
