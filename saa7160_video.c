#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/jiffies.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <linux/atomic.h>
#include <linux/fs.h>
#include <linux/err.h>
#include <linux/pci.h>
#include "saa7160_core.h"
#include <linux/pci_regs.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/ktime.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-fh.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>
#include <media/v4l2-ctrls.h>

#define DRV_NAME "saa7160_video"

MODULE_DESCRIPTION("M0 bring-up/capture for the SAA7160-class composite input of the PEXHDCAP60L");
MODULE_AUTHOR("PEXHDCAP60L campaign");
MODULE_LICENSE("GPL");

static int hold_ms = 20000;
module_param(hold_ms, int, 0444);
MODULE_PARM_DESC(hold_ms, "How long the started VI ring is left running, in ms (default 20000). Sampled in 250 ms windows exactly like the probe's hold_observe, because ring duty (spec 457 s14) is defined as the fraction of those windows that saw at least one completion.");

static char *adump = "";
module_param(adump, charp, 0444);
MODULE_PARM_DESC(adump, "M2: path the 196608-byte AI scratch window (buffer+0xc0000..0xf0000, the pages the AI tables map from C2) is written to at teardown. Empty string (default) = skip. Before C2 this file started at buffer+0xbf000 and was 266240 bytes, so its byte offsets are not comparable across the merge. See also ameter.");

static char *dump = "/tmp/m0.yuv";
module_param(dump, charp, 0444);
MODULE_PARM_DESC(dump, "Path the payload window (buffer+0x10000, 720*480*2 = 691200 bytes of packed YUYV) is written to at the end of the hold, then read back at two separate file positions and compared (the proven dmadumpfile pattern, probe.c:1127 dma_payload_snapshot + probe.c:1190 dma_report). Empty string = skip the dump.");

static int serv_ms = 30;
module_param(serv_ms, int, 0444);
MODULE_PARM_DESC(serv_ms, "Minimum spacing of the MSI-driven completion service in ms; the certified string is msiserv=30 (probe.c:535). The service is armed only while the hold runs, and it is the ONLY thing that drives the ring - there is no timer, no viresub (spec 457 s6, note 450).");

static int twinit = 1;
module_param(twinit, int, 0444);
MODULE_PARM_DESC(twinit, "1 = also write the upstream parrot TW9990 init (02=40 03=a0 0d=00 1a=0a 25=b8 2d=1c), BEFORE the vendor 14-entry table so 0x03 ends at 4e. The runner baseline of every certified pass sets twinit=1, and its values match a capturing pass's 0x94 map at 06/08/15/1a (notes 466-467); M0's default of 0 is the deviation from the certified recipe. S-OPEN 2.");

static int fe_twin = 1;
module_param(fe_twin, int, 0444);
MODULE_PARM_DESC(fe_twin, "1 (default) = write slave 0x94 IN_FORM reg 0x02 = 0x40 (composite input enabled on MUX0) as its own step before the upstream table, which is what the certified I2C transaction stream does (note 485: the certified pass writes it twice, once as twin and once as the first byte of twinit). 0 = skip.");
static int vi_retry;
module_param(vi_retry, int, 0444);
MODULE_PARM_DESC(vi_retry, "N > 0 = notes/507: during the hold, once a second, if TAGACK is still 0 AND 0x0fe0 is pinned at the dead signature (line count 2048), issue the vendor stop/ack/restart trio M0 already uses in its WIN_SEQBRK branch - 0x0fe8 = 000003fe, 0x0000 = 00010000, 0x0000 = d0020000 - up to N times. Justification from the archive: the healthy certified pass issues that pair 15 times (pass 185450) while the flaked dead pass issued it twice (184621), and both passes are byte-identical in 1,030 of 1,032 state cells; so starting the VI more than once is normal vendor traffic, and a restart-until-alive loop is both a probe of the race and, if it works, the recovery path the shipped driver needs anyway. Default 0 = never retry.");
static int vi_retries_done;
static int ladder_retry;
module_param(ladder_retry, int, 0444);
MODULE_PARM_DESC(ladder_retry, "N > 0 = notes/508: during the hold, once a second while TAGACK is 0 and 0x0fe0 is pinned at the dead signature, run the WHOLE VI start ladder again (vi_start_ladder) rather than the bare stop/ack/start trio. Pass 190855 settled that question: twelve trios changed nothing, and the archive shows the geometry ordering is already right in M0 (0x0300/0x0344/0x0354 at TW 5707-5710, the start word at TW 5778 - the same ~70-write spacing the certified trace has: TW 1484 geometry, TW 1554 start). So if anything can make this card start, it has to re-arm everything the ladder arms: BAM tags, the MMU kick, the stream unit, the geometry, and the start word together. Default 0.");
static int ladder_retries_done;
static int clkext5;
static int pagestrobe;
module_param(pagestrobe, int, 0444);
MODULE_PARM_DESC(pagestrobe, "1 = write the three per-page strobes the vendor's own cold-start initialization issues and our certified recipe never does (notes/521: disassembly of bin/SA7160.X64.SYS function 0x64ad0, the stretch between the SA7160_HwInitialize print and the first SA7160_HARDWARE_I2C_RESET print). The vendor writes +0xff0 = 1 on EVERY page it is about to use - 0x8ff0, 0x9ff0, 0xaff0, 0xeff0, 0xfff0 - and our recipe issues only the first three, skipping the GPIO page (0xeff0) and page 0xf000 (0xfff0); it also writes 0xbfe8 = 0x1fff, the coprocessor engine-0 soft-reset-release word, which we never touch. This is the only difference found between a known-good cold-start init read out of the vendor binary and the recipe that captures for us, and 0xeff0 matters for a second reason: the GPIO page is the one page whose writes we have watched gating what lands (notes/454-456). Default 0.");
module_param(clkext5, int, 0444);
MODULE_PARM_DESC(clkext5, "1 = immediately before the VI start word, switch VI0's clock to EXTERNAL the way the reference Linux driver does (notes/513): saa716x_vip_start() calls saa716x_set_clk_external() as its LAST step before writing VI_MODE, which writes CGU_FS1_5 (0x1304c) = 2 and CGU_ESR_5 (0x131f4) = 0 - 'VI 0 clk' and 'disable divider' in its own comments. Our Windows-derived recipe writes the opposite pair at bring-up (TW 13/14: 0x1304c = 0 'FS1 source = PLL', 0x131f4 = 1 'ESR fractional divider') and never touches them again, in both drivers, so this is a real reference-driver step we have never issued on this card. The VI sitting pinned at 0x0fe0 = 08000000 - never one line - is exactly what a missing capture clock looks like. Default 0.");
static bool geom_dbg;
module_param_named(geom_dbg, geom_dbg, bool, 0444);
MODULE_PARM_DESC(geom_dbg, "1 = print the geometry refresh on every slice.");
static int geomrefresh;
static int lshrink;
static int geomcycle;
static int i2cplay_at;
module_param(i2cplay_at, int, 0444);
MODULE_PARM_DESC(i2cplay_at, "Where the i2cplay= stream is injected. 0 (default, every pass so far) = immediately before the VI start ladder, after fe_bringup. 1 = before fe_bringup, so the driver's own front-end block becomes the late application. notes/538: BB (the 26-write crossbar table) and HH (its first 13 writes) capture when replayed late, yet M0 already writes that same block early - so the surviving question is whether the second application matters because of its position or simply because it is a second application. Only 1 changes behaviour, and only together with i2cplay=.");

static int fpgasft;
static char *i2cplay;
module_param(i2cplay, charp, 0444);
MODULE_PARM_DESC(i2cplay, "path to a log containing the probe driver's recorded I2C bus traffic ('I2CW 00c000 = <word>', framed bits inline). N > 0 in effect: every such word, in file order, is replayed through mst_push() on this card immediately before the VI start ladder - the same engine, the same framing, the same per-word handshake. Notes/535: with censuses stripped, M0's I2C stream is a proper subset of the probe's - 243 distinct records only in the probe (TW9990 163, route expander 126, crossbar 95) against 2 only in M0. The TW9990 produces the BT.656 stream the VI consumes, so under-programming it is the one asymmetry that explains a VI with no VID_START_IN, no FID toggles and no breaks while every MMIO cell matches a capturing pass. This is the direct test: same certified MMIO recipe, byte-identical bus traffic. Default NULL (off).");

static int i2cw;
module_param(i2cw, int, 0444);
MODULE_PARM_DESC(i2cw, "1 = log every framed I2C data word the driver puts on engine 1 (0xc000), in the probe's own format: 'I2CW 00c000 = <word>', framing bits inline. Notes/533: the probe has logged these since the instrument was built and a capturing pass contains 4,500 of them - slaves 0x94 (0x194/0x195), 0x98 (0x198), 0x88 (0x188), 0x9c (0x199/0x189) - while M0 has never logged a single one. Every 'the front-end traffic is the same' claim in this campaign was therefore MMIO-only. A TW9990 and a route expander can reach identical register contents through different transaction orders (resets, power sequencing, standard latches), and only one order may start the output stage - so the ordered transaction stream, not just the end state, is what must match. Default 0.");
module_param(fpgasft, int, 0444);
MODULE_PARM_DESC(fpgasft, "1 = write the two things the vendor's own start function 0x5d720 issues that our recipe has NEVER issued in any pass (notes/531): 0x0ff4 = the live read-back of 0x0ffc (the FPGA soft-reset status copied into its partner cell, sites 0x5e16f/0x5e17c - a shadow write we do in no pass at all), and zero the BAM block 0x8028..0x8044 (site range 0x5fea4..0x5ff1b; our certified trace writes 0x8044 but never 0x8028). Everything else on the vendor's path to the VI start - 0x8000 = 0x40 then 7, 0x0020/0x0024/0x0040/0x0160/0x0164/0x0284 = 0, the zeroing of 0x0340/0x0348/0x034c/0x0350/0x0358/0x035c, 0x8004..0x8020 = 0, 0x8024 = 7, the CGU pre-phase 0x13124/0x13014 = 1 then 0x1304c = 0/0x131f4 = 1, VI stop, 0x0fe4 = 0, 0x0fe8 = 0x3ff, 0x0180/0x0184/0x0380/0x0390/0x0394 = 0, the MMU kick 0x9004/0x9008 clear-then-set bit 6, 0x0fe4 = 0x3ff, then 0x1304c = 2 / 0x131f4 = 0 and the OR of 0xd0020000 - is already present in our recipe, so this is the complete remainder of the diff. Default 0.");
module_param(geomcycle, int, 0444);
MODULE_PARM_DESC(geomcycle, "N > 0 = during the hold, at N-second intervals walk through the OTHER geometry presets the vendor's own driver keeps in .data (notes/528: the preset block at .data 0x32bb00 is a list of (offset, value) pairs; our seven geomlive720 constants appear there VERBATIM as one preset, which exonerates our constants, and the neighbouring presets differ only in 0x0140, 0x0144, 0x0304, 0x0300 and 0x0100 - the pitch cells 0x0344/0x0354 are identical in every preset, so the buffer layout is untouched). This is a bounded, vendor-sourced search over geometry latches - different from geomrefresh (same values again) and from lshrink (the strike search the VI never lets us enter). Presets tried, in order: 00880002/035800f2/02d000f0/800020a1/00004001, then 00860000/035600f0/02d000f0/800020a0/01004001, then the 288-line PAL pair, then its 01004001 variant. Default 0.");
module_param(lshrink, int, 0444);
MODULE_PARM_DESC(lshrink, "N > 0 = during the hold, do what the vendor's worker thread does with a breaking window: it reads VI status 0x0fe0, and when bit 7 (WIN_SEQBRK) is set it counts a strike; after 10 strikes it subtracts 4 from the geometry with a >=4 guard and keeps going (disassembly of bin/SA7160.X64.SYS, worker body 0x66aa0: 0xfe0 read at 0x6a22f, bit-7 branch at 0x6a243, strike counter, shrink at 0x6a2d2/0x6a2ec). The same thread re-kicks the VI on that cadence (0x0fe8 = 0x3fe, then 0x0000 = 0x00010000 stop, then 0x0000 = 0xd0020000 start) - M0 already has that as vi_retry. What we have never done is SEARCH for the line count: our geometry is the frozen set of constants from a DVI-era dump, and the vendor instead walks it down 4 lines at a time while the window breaks. WHICH field: this description used to claim the line count lives in the high halves of 0x0140/0x0144; notes/749 decoded the pair over five modes and it is wrong - 0x0140 = horizontal_start << 16 and 0x0144 = ((horizontal_start + width) << 16) | height, confirmed by high16(0x0144) - high16(0x0140) == active width at 640x480, 1024x768 at four rates, 1280x1024, SNES and 1080p. So 1 shrinks the height, the LOW half of 0x0144, and leaves the horizontal window alone; 2 keeps the original high-half walk for comparison. Default 0.");
module_param(geomrefresh, int, 0444);
MODULE_PARM_DESC(geomrefresh, "N > 0 = during the hold, every N ms re-write the capture geometry from its OWN live read-back (0x0344, 0x0354, 0x0300, 0x0304, 0x0140, 0x0144) without waiting for anything. Notes/511: in a healthy certified pass those cells are re-written 625 times, always as read-modify-write of the live value ('msiserv: PSU_PITCH1 re-written with its OWN live value'), and in BOTH dead cases - M0 and the flaked certified pass 184621 - exactly once, by the ladder itself. Every other explanation for the difference is now closed (state equality in 1,023 of 1,024 cells, write equivalence, timing both directions, restart and full-ladder replay, the second PCIe function), so the remaining untested item is whether an unconditional geometry latch kick starts the first window instead of waiting for a completion that only a running window would produce. 20 is a sensible first value (the healthy cadence is one re-write per frame, ~17 ms at 720x480i). Default 0.");
static int prestart_ms;
module_param(prestart_ms, int, 0444);
MODULE_PARM_DESC(prestart_ms, "N > 0 = wait N ms immediately before the VI start ladder (notes/505). The certified recipe reaches its VI start about 11.6 s after the front end was last touched; M0 reaches the same point in a few seconds. Pass 184621 vs 185450 - the SAME certified string, once dead and once capturing - have identical write sequences and identical state across 1,030 read cells, differing only in 0x0fe0, so whatever decides it is not state: it is whether the VI starts emitting lines, which is a settling/timing question. The probe has a soak_ms knob for exactly this; M0 never had one. Default 0.");
static int sunit;
module_param(sunit, int, 0444);
MODULE_PARM_DESC(sunit, "N > 0 = notes/500: read the stream-unit cells this driver writes - unit 0 at 0x6004/08/0c/14/18/1c/20 plus mailbox 0x8168, unit 1 at 0x7004/08/0c/14/18/1c/20 plus mailbox 0x818c - in three rounds a second apart, taken BEFORE quiesce so the engine is still armed, exactly where the probe takes its series (pass 182206: the page ANSWERS, UR count unchanged at 33, unit 0 shows 0x600c = 00000200 and 0x6014/0x6018 = 01400000 while 0x6004 and 0x601c read 0 and nothing moves between rounds). N is a hard cap on the reads per pass, 19 cells per round, so 40 buys two complete rounds and 3 buys three cells of nothing useful (pass m1p-133030 ran sunit=3 and printed nothing at all: the only call site sat past the `m1: the node is live` return, so the knob had been unreachable in every m1 pass since M1 shipped). From this build m1 mode takes one round at ring arm and one at STREAMOFF, which is the armed-but-starved versus stopped discriminator for AI1. Default 0.");
static int sunit_reads;
static int d88times = 3;
module_param(d88times, int, 0444);
MODULE_PARM_DESC(d88times, "How many times to take the crossbar census after the front-end block (default 3). notes/494: crossbar reg 0x01 reads 68 in the probe - capturing AND dead - but 78 in M0, and neither driver writes reg 0x01. Repeating the census asks whether that bit is a latched mode or a live status. 1 = take it once.");
static int d88 = 1;
module_param(d88, int, 0444);
MODULE_PARM_DESC(d88, "1 (default) = read the crossbar (slave 0x88) register census right after the front-end block, the same four ranges and framing the probe added in notes/491 and the same ranges the 27-entry table touches. Recorded for the first time in certified pass 174158, where all 26 crossbar values were present in the chip; this is the comparison that decides whether M0's front-end writes land. 0 = skip.");
static int mst9c = 1;
module_param(mst9c, int, 0444);
MODULE_PARM_DESC(mst9c, "1 (default) = the MST3367 digital receiver at slave 0x9c, which the CERTIFIED recipe probes and pokes even on a composite capture (note 485: the first I2C transaction stream we ever recorded - the reads answer, 0x014 = 25, 0x054 = 20, 0x00e = 48, so the chip is alive on the bus with no digital source). Eleven two-transaction reads then four writes (054 = 20, 00e = 48, 04c, 48), placed immediately before vstart21 exactly as the certified stream has them. Digital/DVI is parked as a feature, but the recipe is the recipe until a pass says otherwise. 0 = skip.");
MODULE_PARM_DESC(mst9c, "1 (default) = the certified recipe's MST3367 traffic on slave 0x9c: 20 paged operations (16 reads and a read-modify-write on reg 0x00e: 48, 4c, 48) in the exact order and values the first fully traced certified pass shows, placed immediately before vstart21. Framed with the same engine and the same recovery as the analog front end; the chip ACKs with no digital source (014 -> 25, 054 -> 20, 00e -> 48). Digital capture stays parked, but the recipe is the recipe until a pass says otherwise (note 485). 0 = skip.");
static int fe_pamp = 1;
module_param(fe_pamp, int, 0444);
MODULE_PARM_DESC(fe_pamp, "1 (default) = the two FPGA proc-amp commands {98 11 ff} then {98 01 00} that the app fires at stream open, which the certified I2C transaction stream places between the TW9990 tables and the c650 crossbar block. M0 never emitted them (note 485). 0 = skip.");

#define DMA_KB		SAA7160_DMA_KB
#define DATA_OFF	SAA7160_DATA_OFF
#define PTAB_CH0	SAA7160_PTAB_CH0
#define PTAB_CH1	SAA7160_PTAB_CH1
#define PTAB_AI0	SAA7160_PTAB_AI0
#define PTAB_AI1	SAA7160_PTAB_AI1
#define AI_DATA_OFF	SAA7160_AI_OFF
#define AI_BYTES	(4096u * SAA7160_AI_PAGES)

#define AI_REACH_OFF	(AI_DATA_OFF + 4096u * (SAA7160_AI_PAGES - 1))

#define AI_DUMP_BYTES	(SAA7160_DMA_KB * 1024u - AI_REACH_OFF)
#define AI_REACH_BYTES	4096u
#define MAP_PAGES	SAA7160_VI_PAGES
#define SENTINEL	0xa5
#define MAP_LEN		0x14ff0
#define FRAME_W		720
#define FRAME_H		480

#define M1_MAX_ROWS	576
#define PAYLOAD_BYTES	(FRAME_W * FRAME_H * 2)
#define PITCH_BYTES	1440

static struct pci_dev *pdev_own;
static struct saa7160_dev *core_ctx;
static void __iomem *mmio;

struct m1_mode {
	u16 w, h;
	bool interlaced;
	u32 g140, g144, g304, g300, g100;
	u32 rate_num, rate_den;
};

static const struct m1_mode m1_modes[] = {
	{ 720, 480, true,  0x00860000, 0x035600f0, 0x02d000f0, 0x800020a1, 0x00004001, 30000, 1001 },
	{ 720, 240, false, 0x00860000, 0x035600f0, 0x02d000f0, 0x000020a1, 0x00004001, 60000, 1001 },

	{ 720, 288, false, 0x008e0000, 0x035e0120, 0x02d00120, 0x000020a1, 0x00004001, 50000, 1000 },

	{ 720, 576, true,  0x008e0000, 0x035e0120, 0x02d00120, 0x800020a1, 0x00004001, 25000, 1000 },

};

struct m1_tw { u32 off, val; };

static int mode;
module_param(mode, int, 0444);
MODULE_PARM_DESC(mode, "N is accepted but NOT applied at load: bring-up is always the certified 720x480 interlaced mode, because three passes showed a line count that disagrees with it cannot be installed before the certified window exists - all 288 from the start leaves the VI writing one scan line, and installing it later leaves TAGACK frozen with every completion a window break, in every ordering tried. The modes are offered by VIDIOC_S_FMT / ENUM_FRAMESIZES instead, which is the path that works: 0 = 720x480 interlaced (certified), 1 = 720x240 single field, 2 = 720x288 single field (the PAL counterpart of mode 1; the live vendor table gives it a fixed 50 fields/s - notes/770), 3 = 720x576 interlaced (the 625-line pairing: two 288-line fields, the vendor's interlaced PAL geometry cells, 25 fps - notes/768).");

#define FCC_YUYV	(1u << 0)
#define FCC_BGR0	(1u << 1)
#define FCC_BGR24	(1u << 2)
#define FCC_NV12	(1u << 3)
#define FCC_YUV420	(1u << 4)

struct m1_fcc {
	u32 fcc;
	u8 mask_bit;
	unsigned int num, den;
	const char *name;
	bool converted;
};

static const struct m1_fcc m1_fccs[] = {

	{ V4L2_PIX_FMT_YUYV,   FCC_YUYV,  2, 1, "YUYV 4:2:2 (native, default)",   false },
	{ V4L2_PIX_FMT_NV12,   FCC_NV12,  3, 2, "NV12 4:2:0 (converted from YUYV)", true },
	{ V4L2_PIX_FMT_YUV420, FCC_YUV420, 3, 2, "YUV420 4:2:0 (converted from YUYV)", true },
	{ V4L2_PIX_FMT_BGR24,  FCC_BGR24, 3, 1, "BGR 8:8:8 (converted from YUYV)", true },
	{ V4L2_PIX_FMT_BGR32,  FCC_BGR0,  4, 1, "BGRX 8:8:8 (converted from YUYV)", true },
};

static const struct m1_fcc *m1_fcc_find(u32 fcc)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(m1_fccs); i++)
		if (m1_fccs[i].fcc == fcc)
			return &m1_fccs[i];
	return NULL;
}

static u32 m1_fcc_sel = V4L2_PIX_FMT_YUYV;

static const struct m1_adv *m1_adv_find(unsigned int w, unsigned int h);
static u8 m1_adv_fcc(unsigned int w, unsigned int h);

static unsigned int m1_img_bytes(const struct m1_mode *m, const struct m1_fcc *f)
{
	return (unsigned int)m->w * m->h * f->num / f->den;
}

static void m1_deliver(void *dst, const u8 *src, size_t cap);
static int m1_img_cur(void);

struct m1_adv {
	u16 w, h;
	bool fam60;
	u8 fcc;
};

#define ADV_ALL5	(FCC_YUYV | FCC_BGR0 | FCC_BGR24 | FCC_NV12 | FCC_YUV420)

static const struct m1_adv m1_advertised[] = {
	{ 160, 120, true, FCC_YUYV }, { 160, 144, false, FCC_YUYV },
	{ 320, 240, true, ADV_ALL5 }, { 352, 240, true, FCC_YUYV },
	{ 352, 288, false, FCC_YUYV }, { 352, 576, false, FCC_NV12 },
	{ 640, 480, true, ADV_ALL5 }, { 720, 240, true, FCC_YUYV },
	{ 720, 288, false, FCC_YUYV }, { 720, 480, true, ADV_ALL5 },
	{ 720, 576, false, FCC_YUYV | FCC_BGR0 | FCC_BGR24 | FCC_YUV420 },
	{ 768, 480, true, FCC_YUYV }, { 768, 576, false, FCC_YUYV },
	{ 800, 600, true, FCC_YUYV }, { 1024, 768, true, FCC_YUYV },
	{ 1280, 720, true, ADV_ALL5 }, { 1280, 768, true, FCC_YUYV },
	{ 1280, 800, true, FCC_YUYV }, { 1280, 960, true, FCC_YUYV },
	{ 1280, 1024, true, FCC_YUYV }, { 1360, 768, true, FCC_YUYV },
	{ 1400, 1050, true, FCC_YUYV }, { 1440, 900, true, FCC_YUYV },
	{ 1440, 1080, true, FCC_YUYV }, { 1680, 1050, true, FCC_YUYV },
	{ 1920, 1080, true, ADV_ALL5 },
};

static char *fps_list;
module_param(fps_list, charp, 0444);
MODULE_PARM_DESC(fps_list, "Comma-separated refresh rates to ADD to every ENUM_FRAMEINTERVALS answer, e.g. 24,25,30,50,60,72,75,85,100,120 or a fraction 60000/1001. Default empty = only the two rates the vendor's own table assigns to each size. This removes the driver's rate cap for applications like AmaRecTV that let a user type a rate; it does not make the card generate one, because the cadence comes from the source (notes/802), and VIDIOC_G_PARM keeps reporting the measured/mode value rather than the requested one.");

static int fmt_try;
module_param(fmt_try, int, 0444);
MODULE_PARM_DESC(fmt_try, "0 (default) = VIDIOC_S_FMT accepts only the sizes in m1_modes, i.e. the ones with geometry words we have actually seen (720x480i, 720x240, 720x288, 720x576i), even though ENUM_FRAMESIZES lists all 26 the vendor publishes. 1 = also accept an advertised size by SYNTHESIZING its geometry cells from the vendor's own rule (notes/vendor-format-table.md: 0x0304 = (hactive << 16) | vactive, 0x0140 = (htotal - hactive - 4) << 16, 0x0144 = 0x0304 + 0x0140, 0x0344 = hactive * 2 for packed YUYV), with htotal 858 for the 60 Hz family and 866 for 50 Hz (the latter read off the vendor's own 720x288 PAL preset, 0x0140 = 0x008e0000). Every such pass prints 'synthesized, unverified' - this is the knob for walking the list, not a claim that the result is correct. Payload is still capped by the VI window either way.");

static const struct m1_mode *m1_mode = &m1_modes[0];

static unsigned long m1_runs;

static bool m1_fmt_user;
static struct m1_tw m1_geom[7];
static unsigned int m1_fw = FRAME_W, m1_fh = FRAME_H;
static unsigned int m1_pitch = PITCH_BYTES;
static unsigned int m1_pay = PAYLOAD_BYTES;

static const struct m1_mode *m1_mode_find(u32 w, u32 h)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(m1_modes); i++)
		if (m1_modes[i].w == w && m1_modes[i].h == h)
			return &m1_modes[i];
	return NULL;
}

static void m1_geom_cells(const struct m1_mode *m, struct m1_tw *g)
{
	g[0] = (struct m1_tw){ 0x0140, m->g140 };
	g[1] = (struct m1_tw){ 0x0144, m->g144 };
	g[2] = (struct m1_tw){ 0x0304, m->g304 };
	g[3] = (struct m1_tw){ 0x0300, m->g300 };
	g[4] = (struct m1_tw){ 0x0100, m->g100 };

	{
		bool synth = true;
		size_t q;

		for (q = 0; q < ARRAY_SIZE(m1_modes); q++)
			if (&m1_modes[q] == m) {
				synth = false;
				break;
			}
		if (!synth || (m->w == 720 && (m->h == 240 || m->h == 288))) {
			g[5] = (struct m1_tw){ 0x0344, m->w * 4 };
			g[6] = (struct m1_tw){ 0x0354, m->w * 2 };
		} else {
			g[5] = (struct m1_tw){ 0x0344, m->w * 2 };
			g[6] = (struct m1_tw){ 0x0354, 0 };
			pci_info(pdev_own, "m1 geom: %ux%u is not a certified row, so the pitch cells follow the vendor's else branch of pseudo 49616: 0x0344 = %08x, 0x0354 = 0 (the *4/*2 pair is reserved for the whitelisted half-height modes)%s\n",
				 m->w, m->h, m->w * 2, synth ? " - synthesized, unverified" : "");
		}
	}
}

	static int m1_mode_apply(const struct m1_mode *m)
{
	unsigned int want = (unsigned int)m->w * m->h * 2u;

	if (want > SAA7160_VI_PAGES * 4096u) {
		pci_info(pdev_own, "m1 mode: %ux%u wants %u bytes of payload and the VI window is only %u pages, so the payload slot has to grow first\n",
			 m->w, m->h, want, SAA7160_VI_PAGES);
		return -EINVAL;
	}
	m1_mode = m;
	m1_fw = m->w;
	m1_fh = m->h;
	m1_pay = want;
	m1_pitch = (unsigned int)m->w * 2u;
	m1_geom_cells(m, m1_geom);
	pci_info(pdev_own, "m1 mode: %ux%u %s, payload %u, pitch %u, line cells 0x0140 = %08x 0x0144 = %08x 0x0304 = %08x, 0x0300 = %08x (bit 31 is the interlace flag); pitch cells 0x0344 = %08x 0x0354 = %08x\n",
		 m->w, m->h, m->interlaced ? "interlaced" : "single field",
		 m1_pay, m1_pitch, m->g140, m->g144, m->g304, m->g300,
		 m1_geom[5].val, m1_geom[6].val);
	return 0;
}

#undef PAYLOAD_BYTES
#undef PITCH_BYTES
#define PAYLOAD_BYTES	(m1_pay)
#define PITCH_BYTES	(m1_pitch)

static void *dma_v;
static dma_addr_t dma_p;
static bool mmu_pte_ok;
static atomic_t msi_tagack = ATOMIC_INIT(0);
static u64 msi_bits[32];
static u64 msi_bits_h[32];
static u32 msi_first_s0, msi_first_s1;
static bool msi_first_seen;
static size_t dma_sz;
static bool msi_owned;

static u32 gpio_wr_shadow;

static atomic_t msi_count;
static atomic_t serv_runs;
static atomic_t serv_breaks;

static atomic_t m1_brk_run;
static bool m1_unlocked_reported;

static const atomic_t serv_nobit0 = ATOMIC_INIT(0);
static bool serv_active;
static bool m1_quitting;
static unsigned long serv_next;

static bool m1_streaming;
static struct work_struct m1_cap_work;

#define M1_PEND		32u
static u32 m1_pend_vs[M1_PEND];
static unsigned int m1_pend_head, m1_pend_tail;
static unsigned long m1_pover, m1_pfall, m1_pdiscard;
static unsigned long rearm_next;
static struct work_struct serv_work;
static atomic_t rearm_count;

static int start_unit1;
module_param(start_unit1, int, 0444);
MODULE_PARM_DESC(start_unit1, "notes/651. 0 (default) = the video client does NOT start or re-arm stream unit 1 (page 0x7004): the audio client owns AI1. 1 = the legacy arrangement in which the video ladder ran the audio unit as well, kept as a fallback while the split settles.");

static int rearm_ms = 500;
module_param(rearm_ms, int, 0444);

MODULE_PARM_DESC(rearm_ms, "Milliseconds between in-hold re-arms of BOTH stream units, the certified rearm/rearm1 pattern at TW 1968-1986 (40 cycles over the certified 20 s hold). Default 500. 0 disables it - and every M0 pass that disabled it delivered exactly one 0x400-byte buffer and then nothing (note 469).");

static int win_total, win_live;
static int poll_total, poll_breaks;

static int trace_writes = 1;
module_param(trace_writes, int, 0444);
MODULE_PARM_DESC(trace_writes, "1 = log every MMIO write the ladder issues, as 'TW n: <offset> = <value>', so the run can be diffed mechanically against notes/bringup-writes.txt (note 460). Tracing is enabled only around the ladder: never in the MSI handler or the completion service. Default 1, because a driver we cannot diff against the certified transcript is a driver we cannot audit. Set 0 only to reduce noise.");

static int vi_state = 1;
module_param(vi_state, int, 0444);
MODULE_PARM_DESC(vi_state, "1 (default) = read back and print the VI/BAM/MMU control set right after the start and again at the end of the pass, in the same form as the probe's regs=3 dump, so it can be compared word by word against pass 104949. Note 460: M0's first runs could not see their own ladder.");

static bool tracing;
static int tw_count;

static inline u32 rd(u32 off);

static void vi_state_dump(const char *tag)
{
	if (!vi_state)
		return;
	pci_info(pdev_own, "state %s: 0x0000=%08x 0x0100=%08x 0x0140=%08x 0x0144=%08x 0x0300=%08x 0x0304=%08x 0x0344=%08x 0x0354=%08x | 0x0fe4=%08x 0x0fe8=%08x 0x0fe0=%08x | 0x8000=%08x 0x8024=%08x | 0x9004=%08x 0x9008=%08x\n",
		 tag, rd(0x0000), rd(0x0100), rd(0x0140), rd(0x0144), rd(0x0300),
		 rd(0x0304), rd(0x0344), rd(0x0354), rd(0x0fe4), rd(0x0fe8),
		 rd(0x0fe0), rd(0x8000), rd(0x8024), rd(0x9004), rd(0x9008));
}

static struct saa7160_dev *m1_ctx;

static inline void raw_w(u32 off, u32 val)
{
	saa7160_wlog(m1_ctx, off, val, 'v');
	writel(val, mmio + off);
}

static bool in_ladder;
static int ladder_gap_ms;
module_param(ladder_gap_ms, int, 0444);
MODULE_PARM_DESC(ladder_gap_ms, "N > 0 = pause N ms after EVERY write issued from inside the VI start ladder (notes/509). The last unexplored axis is time inside the ladder itself: the probe's ladder takes seconds because its own reads, MSI waits and tracing sit between its steps, while M0 issues the same writes back to back. Pass 191329 settled the rest - M0's final register state is identical to a capturing probe pass in 1,023 of 1,024 read cells, the only difference being 0x0fe0 itself - so if anything decides the first line, microsecond spacing is a candidate. Try 10 (M0's ladder is ~180 writes, so +1.8 s, near the probe's own ladder duration). Default 0.");

static int ladder_check;
module_param(ladder_check, int, 0444);
MODULE_PARM_DESC(ladder_check, "1 = after every ladder write, read the liveness pair 0x0000 and 0x8000. If both read all-ones the endpoint died from that exact write: print it, dump the write journal, and stop writing. Off by default because the read is one more thing between beats.");
static int ladder_dead;

static bool mmio_dead(void)
{
	return saa7160_mmio_read(core_ctx, 0x0000) == 0xffffffff &&
	       saa7160_mmio_read(core_ctx, 0x8000) == 0xffffffff;
}

static void tw(u32 off, u32 val)
{
	if (ladder_dead) {
		if (tracing && trace_writes)
			pci_info(pdev_own, "TW %d: %06x = %08x - SUPPRESSED, the endpoint died at write %d\n", tw_count++, off, val, ladder_dead);
		return;
	}
	if (tracing && trace_writes)
		pci_info(pdev_own, "TW %d: %06x = %08x\n", tw_count++, off, val);
	saa7160_wlog(m1_ctx, off, val, 'v');
	raw_w(off, val);
	if (in_ladder && ladder_check && mmio_dead()) {
		ladder_dead = tw_count;
		pci_err(pdev_own, "LADDER DEAD: the endpoint stopped answering immediately after write %d - %06x = %08x. Every later beat of the ladder is suppressed; the write journal below says what led up to it.\n",
			 ladder_dead, off, val);
		saa7160_wlog_dump(m1_ctx, "the write that took the endpoint off the bus");
	}
	if (in_ladder && ladder_gap_ms > 0)
		msleep(ladder_gap_ms);
}

static void m1_geom_issue(const struct m1_tw *g, const char *tag)
{
	size_t k;

	for (k = 0; k < ARRAY_SIZE(m1_geom); k++)
		tw(g[k].off, g[k].val);
	pci_info(pdev_own, "m1 geom: %s - line cells 0x0140 = %08x 0x0144 = %08x 0x0304 = %08x, 0x0300 = %08x\n",
		 tag, g[0].val, g[1].val, g[2].val, g[3].val);
}

static inline void w(u32 off, u32 val)
{
	if (off + 4 <= MAP_LEN)
		tw(off, val);
}

static int sweepall = 1;
module_param(sweepall, int, 0444);
MODULE_PARM_DESC(sweepall, "1 (default) = after the VI-page sweep, state-map the same windows the prototype maps with sweepall=1 (VI1, BAM, MMU configs, MSI, both I2C engines, GPIO, PHI_0, GREG, CGU/SCR, the four answering DCS cells) as SWEEP lines, so a capturing pass and a dead pass can be diffed page by page. Never touches the measured holes (0x6000/0x7000 stream pages, GREG above 0x12028, most of the DCS block). 0 = skip.");

static int sweepvi = 1;
module_param(sweepvi, int, 0444);
MODULE_PARM_DESC(sweepvi, "1 (default) = after quiesce, dump every register of the VI0 page below 0x1000 as `reg %06x = %08x`, matching the certified pass's deferred post-start sweep, so the capturing and dead states can be diffed register by register (note 479). 0 = skip it.");

static int readhist = 1;
module_param(readhist, int, 0444);
MODULE_PARM_DESC(readhist, "1 (default) = record every MMIO read of BAR0 by offset and print a per-offset count (RDHIST lines) at the end of the pass. The prototype does the same with readtrace=1.");

#define M0_RT_MAX 1900
static struct { u32 off; u32 n; int after_write; u32 first_val; } m0_rt[M0_RT_MAX];
static int m0_rt_n;
static int m0_rd_total;
static int rd_in_sweep;

static void rd_note(u32 off, u32 v)
{
	int i;

	if (!readhist || rd_in_sweep)
		return;
	m0_rd_total++;
	for (i = 0; i < m0_rt_n; i++) {
		if (m0_rt[i].off == off) {
			m0_rt[i].n++;
			return;
		}
	}
	if (m0_rt_n >= M0_RT_MAX)
		return;
	m0_rt[m0_rt_n].off = off;
	m0_rt[m0_rt_n].n = 1;
	m0_rt[m0_rt_n].after_write = tw_count;
	m0_rt[m0_rt_n].first_val = v;
	m0_rt_n++;
}

static void rd_report(void)
{
	int i;

	if (!readhist || !pdev_own)
		return;
	pci_info(pdev_own, "=== read map: %d read(s) inside BAR0 across %d distinct offset(s), %d write(s) traced ===\n",
		 m0_rd_total, m0_rt_n, tw_count);
	for (i = 0; i < m0_rt_n; i++)
		pci_info(pdev_own, "RDHIST %06x  read %u time(s), first after write #%d, first value %08x\n",
			 m0_rt[i].off, m0_rt[i].n, m0_rt[i].after_write,
			 m0_rt[i].first_val);
}

static inline u32 rd(u32 off)
{
	u32 v = saa7160_mmio_read(core_ctx, off);

	rd_note(off, v);
	return v;
}

static int dcs_clears = 1;
module_param(dcs_clears, int, 0444);
MODULE_PARM_DESC(dcs_clears, "1 (default) = clear 0x014fe8 = 3 at every point the certified pass does: after the clock bring-up (TW 19), after the BAM buffer-count writes (TW 1444), as the first write of the hold (TW 1866) and four times through the tail. 0 = only the single early clear M0 had through notes 458-477.");

static void dcs_clear(const char *why)
{
	u32 before, after;

	if (!dcs_clears)
		return;
	before = rd(0x14fe0);
	tw(0x014fe8, 0x00000003u);
	after = rd(0x14fe0);
	pci_info(pdev_own, "dcs clear: 0x014fe8 = TOUT|ERROR (%s); 0x14fe0 INT_STATUS = %08x before the clear, %08x after (bit0 TOUT, bit1 ERROR)\n",
		 why, before, after);
}

static void tail_parityfix(void)
{

	if (!dcs_clears)
		return;
	tw(0x00bfdc, 0x000000c7u);
	dcs_clear("tail, certified TW 3973");
	tw(0x00cfdc, 0x000000c7u);
	dcs_clear("tail, certified TW 3975");
	tw(0x00b010, 0x00000104u);
	tw(0x00b014, 0x00000151u);
	dcs_clear("tail, certified TW 3978");
	tw(0x00c010, 0x00000104u);
	tw(0x00c014, 0x00000151u);
}

static void dcs_bringup(void)
{

	w(0x14000, 0x00000016);
	w(0x14fe8, 0x00000003);
}

static void clk_bringup(void)
{
	static const u32 run[] = { 0x130ec, 0x130f0, 0x130f4, 0x130f8, 0x130fc,
		0x13104, 0x1310c, 0x13114, 0x13118, 0x13120 };
	size_t i;

	for (i = 0; i < ARRAY_SIZE(run); i++)
		w(run[i], 1);

	w(0x13124, 1); w(0x13014, 1); w(0x1304c, 0); w(0x131f4, 1);
	w(0x13128, 1); w(0x13018, 1); w(0x13050, 0); w(0x131f8, 1);
}

static void msi_page_init(void)
{
	int i;

	w(0xa000, 0);
	w(0xa004, 1);
	for (i = 0; i < 50; i++)
		w(0xa008 + 4 * i, 0x01000000);
}

static int mmu_handshake;
module_param(mmu_handshake, int, 0444);
MODULE_PARM_DESC(mmu_handshake, "The vendor MMU readiness step, which our bring-up has never done (P:48101-48117, notes/677). 1 = poll bit 7 of 0x902c only, read-only. 2 = also do the vendor bit 6 clear-then-set pulse, which is what makes the bit come up there. Default 0 = today's behaviour. The vendor waits at most 1000 x 10 us and continues even on timeout, so this cannot stall the ladder.");

static void mmu_ready_probe(void)
{
	u32 v = rd(0x902c);
	u32 i;

	if (mmu_handshake >= 2) {
		tw(0x902c, v & ~0x40u);
		tw(0x902c, v | 0x40u);
		v = rd(0x902c);
	}
	for (i = 0; i < 1000; i++) {
		if (v & 0x80u)
			break;
		usleep_range(9, 15);
		v = rd(0x902c);
	}
	if (v & 0x80u)
		pci_notice(pdev_own, "mmu handshake: 0x902c bit7 up after %u poll(s), word %08x%s\n",
			 i, v, mmu_handshake >= 2 ? " (after the bit6 pulse)" : "");
	else
		pci_notice(pdev_own, "mmu handshake: bit7 of 0x902c did not come up in 1000 polls, word %08x. The vendor times out here too and continues, so the ladder proceeds.\n", v);
}

static void mmu_program(void)
{
	int n;

	saa7160_dma_map_build(core_ctx);

	w(0xafc8, 0xffffffff); w(0xafcc, 0xffffffff);
	w(0xafe0, 0x00000c01);
	w(0xaff0, 1);
	w(0x9ff0, 1);
	w(0x8ff0, 1);
	msi_page_init();
	w(0x9000, 0x14);
	w(0x9004, 7); w(0x9008, 7);
	w(0x0000, 0x00010000);
	for (n = 0; n < 8; n++) {
		dma_addr_t a0 = dma_p + PTAB_CH0 + 0x2000 * n;
		dma_addr_t a1 = dma_p + PTAB_CH1 + 0x2000 * n;

		w(0x9044 + 8 * n, (u32)a0); w(0x9048 + 8 * n, (u32)((u64)a0 >> 32));
		w(0x9084 + 8 * n, (u32)a1); w(0x9088 + 8 * n, (u32)((u64)a1 >> 32));
	}
	w(0x902c, 7);
	w(0x9030, 7);
	for (n = 0; n < 8; n++) {
		dma_addr_t a10 = dma_p + PTAB_AI0 + 0x1000 * n;
		dma_addr_t a11 = dma_p + PTAB_AI1 + 0x1000 * n;

		w(0x92c4 + 8 * n, (u32)a10); w(0x92c8 + 8 * n, (u32)((u64)a10 >> 32));
		w(0x9304 + 8 * n, (u32)a11); w(0x9308 + 8 * n, (u32)((u64)a11 >> 32));
	}
	{
		dma_addr_t pstart = dma_p + DATA_OFF;
		dma_addr_t pend = pstart + 4096ULL * MAP_PAGES - 1;
		dma_addr_t ai_lo = dma_p + AI_DATA_OFF;
		dma_addr_t ai_hi = dma_p + AI_REACH_OFF + 4095;

		pci_info(pdev_own, "dma: buffer %pK bus %pad size %zu KiB, payload window bus %pad..%pad (%d pages mapped), AI pages bus %pad..%pad (%d pages mapped), page tables at 0x%05x/0x%05x/0x%05x/0x%05x, sentinel 0x%02x\n",
			 dma_v, &dma_p, dma_sz / 1024, &pstart, &pend, MAP_PAGES,
			 &ai_lo, &ai_hi, SAA7160_AI_PAGES,
			 PTAB_CH0, PTAB_CH1, PTAB_AI0, PTAB_AI1, SENTINEL);
	}

	{
		const u32 *vi = (const u32 *)((u8 *)dma_v + PTAB_CH0);
		const u32 *ai = (const u32 *)((u8 *)dma_v + PTAB_AI0);
		int last_vi = SAA7160_PTAB_VI_ENTRIES - 1, last_ai = SAA7160_PTAB_AI_ENTRIES - 1;
		dma_addr_t vi0 = ((dma_addr_t)vi[1] << 32) | vi[0];
		dma_addr_t vet = ((dma_addr_t)vi[2 * last_vi + 1] << 32) | vi[2 * last_vi];
		dma_addr_t ai0 = ((dma_addr_t)ai[1] << 32) | ai[0];
		dma_addr_t ait = ((dma_addr_t)ai[2 * last_ai + 1] << 32) | ai[2 * last_ai];
		dma_addr_t x_vi0 = dma_p + DATA_OFF;
		dma_addr_t x_vet = dma_p + DATA_OFF + 4096ULL * (MAP_PAGES - 1);
		dma_addr_t x_ai0 = dma_p + AI_DATA_OFF;
		dma_addr_t x_ait = dma_p + AI_DATA_OFF + 4096ULL * (SAA7160_AI_PAGES - 1);

		pci_info(pdev_own, "map check%s: VI ch0 table0 entry0 bus %pad entry%d bus %pad; AI0 table0 entry0 bus %pad entry%d bus %pad (this map says %pad / %pad / %pad / %pad)\n",
			 (vi0 == x_vi0 && vet == x_vet && ai0 == x_ai0 && ait == x_ait) ? "" : " MISMATCH",
			 &vi0, last_vi, &vet, &ai0, last_ai, &ait,
			 &x_vi0, &x_vet, &x_ai0, &x_ait);
	}
}

static int subsys_board_ok(void)
{
	u8 model = pdev_own->subsystem_vendor & 0xff;

	if (model == 0x17 || model == 0x19)
		return 1;
	pci_warn(pdev_own, "subsystem model byte 0x%02x is not 0x17/0x19: GPIO writes refused (probe.c:1562)\n",
		 model);
	return 0;
}

static void gpio_vendor_init(void)
{
	if (!subsys_board_ok())
		return;
	tw(0xe008, 0);
	tw(0xe004, 0);
	gpio_wr_shadow = 0;
	tw(0xe00c, 0xfbec3f93);
}

static void gpio_hwchoreo(void)
{
	static const struct { u32 off, val, ms; } hwseq[] = {
		{ 0xe004, 0x00004000, 20 }, { 0xe004, 0x0000c000, 20 },
		{ 0xe004, 0x00008000, 20 },
		{ 0xe004, 0x00000000, 20 }, { 0xe004, 0x00000000, 20 },
		{ 0xe004, 0x00000000, 20 }, { 0xe004, 0x00000000, 20 },
		{ 0xe004, 0x00000000, 20 }, { 0xe004, 0x00000000, 20 },
		{ 0xe004, 0x00000000, 20 }, { 0xe004, 0x00008000, 100 },
		{ 0xe004, 0x0000c000, 20 }, { 0xe004, 0x0000c000, 20 },
		{ 0xe004, 0x00008000, 20 }, { 0xe004, 0x00000000, 20 },
		{ 0xe004, 0x00008000, 20 }, { 0xe00c, 0xfbec7f93, 20 },
		{ 0xe00c, 0xfbec3f93, 20 }, { 0xe004, 0x00008000, 20 },
		{ 0xe00c, 0xfbec7f93, 20 }, { 0xe00c, 0xfbec3f93, 20 },
		{ 0xe004, 0x00008000, 20 }, { 0xe00c, 0xfbec7f93, 20 },
		{ 0xe00c, 0xfbec3f93, 20 }, { 0xe004, 0x00008000, 20 },
		{ 0xe00c, 0xfbec7f93, 20 }, { 0xe00c, 0xfbec3f93, 20 },
		{ 0xe004, 0x00008000, 20 }, { 0xe004, 0x00000000, 20 },
		{ 0xe004, 0x00008000, 20 },
	};
	size_t q;

	if (!subsys_board_ok())
		return;
	for (q = 0; q < ARRAY_SIZE(hwseq); q++) {
		tw(hwseq[q].off, hwseq[q].val);
		if (hwseq[q].off == 0xe004)
			gpio_wr_shadow = hwseq[q].val;
		msleep(hwseq[q].ms);
	}
	pci_info(pdev_own, "hwchoreo: %zu vendor GPIO beats (probe.c:6242), 0xe000 = %08x 0xe004(shadow) = %08x 0xe00c = %08x\n",
		 ARRAY_SIZE(hwseq), rd(0xe000), gpio_wr_shadow, rd(0xe00c));
}

static void gpio_park_route(void)
{
	if (!subsys_board_ok())
		return;
	tw(0xe004, gpio_wr_shadow & ~0x40u);
	gpio_wr_shadow &= ~0x40u;
	msleep(50);
	tw(0xe004, 0x0002c048);
	gpio_wr_shadow = 0x0002c048;
	msleep(50);
	tw(0xe004, 0x0002c048);
	pci_info(pdev_own, "gpio: parked at the certified analog route state 0xe004(shadow) = %08x 0xe000 = %08x 0xe00c = %08x\n",
		 gpio_wr_shadow, rd(0xe000), rd(0xe00c));
}

static void greg_routing(void)
{
	w(0x12010, 0x06080f8c);
	w(0x12014, 0x00000321);
	w(0x12028, 0x00000000);
	w(0x1200c, 0x00000c00);
}

static const struct { u32 off, val; } replay_page0[] = {
	{ 0x0100, 0x01004201 }, { 0x0140, 0x03380001 }, { 0x0144, 0x0ab80439 },
	{ 0x0300, 0x000020a1 }, { 0x0304, 0x07800438 }, { 0x0344, 0x00000f00 },
	{ 0x0354, 0x00000000 }, { 0x0020, 0 }, { 0x0024, 0 }, { 0x0040, 0 },
	{ 0x0160, 0 }, { 0x0164, 0 }, { 0x0180, 0 }, { 0x0184, 0 }, { 0x0284, 0 },
	{ 0x0340, 0 }, { 0x0348, 0 }, { 0x034c, 0 }, { 0x0350, 0 }, { 0x0358, 0 },
	{ 0x035c, 0 }, { 0x0380, 0 }, { 0x0390, 0 }, { 0x0394, 0 },
};

static void mmu_kick(u32 reg)
{
	w(reg, 0x00000007); msleep(5);
	w(reg, 0x00000047); msleep(50);
}

static void fpga_hs_handshake(void)
{
	tw(0xe004, 0x00000004); gpio_wr_shadow = 4;	msleep(10);
	tw(0xe004, 0x00000000); gpio_wr_shadow = 0;	msleep(10);
	tw(0xe004, 0x00020004); gpio_wr_shadow = 0x20004; msleep(10);
	tw(0xe004, 0x00000000); gpio_wr_shadow = 0;
}

static void replay_unit(void)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(replay_page0); i++)
		w(replay_page0[i].off, replay_page0[i].val);
	fpga_hs_handshake();
	w(0x13014, 1);
	mmu_kick(0x9004);
	mmu_kick(0x9008);
	w(0x8168, 0x00000040); msleep(5);
	w(0x8168, 7);
	for (i = 0; i < 8; i++)
		tw(0x816c + 4 * i, 0);
	w(0x13064, 0); msleep(10);
	mmu_kick(0x902c);

	w(0x6004, 0x80000000); w(0x601c, 0); w(0x6008, 0);
	w(0x6004, 0x30000000); w(0x600c, 0x00000200);

	w(0x6014, 0x01400000); w(0x6018, 0x01400000);
	w(0x6020, 0x0000000f);
	w(0x6004, 0x300000f0); msleep(10);
	w(0x13064, 0x00000008); msleep(10);
	w(0x13030, 1);
	mmu_kick(0x9030);
	w(0x818c, 0x00000040); msleep(5);
	w(0x818c, 7);
	for (i = 0; i < 8; i++)
		tw(0x8190 + 4 * i, 0);

	w(0x7004, 0x80000000); w(0x701c, 0); w(0x7008, 0);
	w(0x7004, 0x30000000); w(0x700c, 0x00000200);
	w(0x7014, 0x01600000); w(0x7018, 0x01600000);
	w(0x7020, 0x0000000f);
	w(0x7004, 0x300000f0); msleep(5);
	w(0x7004, 0x400000f0);
	w(0xafe8, 0x00000001);

	w(0xafec, 0x00060000);
}

static void bam0_setup(void)
{
	int t;

	tw(0x8000, 0x00000040);
	for (t = 0; t < 40; t++) {
		if (rd(0x8000) == 0)
			break;
		msleep(25);
	}
	tw(0x8000, 7);
	tw(0x8024, 7);
	dcs_clear("after the BAM buffer-count writes, certified TW 1444");
	for (t = 0; t < 8; t++)
		tw(0x8028 + 4 * t, 0);
	for (t = 0; t < 8; t++)
		tw(0x8004 + 4 * t, 0);
	tw(0x8020, 0);
	pci_info(pdev_own, "bam: 0x8000 = %08x 0x8024 = %08x, ch0/ch1 tag slots zeroed (TW 1351-1353)\n",
		 rd(0x8000), rd(0x8024));
}

static bool i2c_wait_idle(void)
{
	int i;

	for (i = 0; i < 100; i++) {
		if (!(rd(0xc008) & 0x880))
			return true;
		msleep(1);
	}
	return false;
}

static void i2c_recover(void)
{
	w(0xc00c, 0x000000c0); msleep(10);
	w(0xc00c, 0x00000080); msleep(10);
	w(0xc00c, 0x00000000); msleep(10);
	w(0xc00c, 0x00000080); msleep(10);
	w(0xc00c, 0x000000c0); msleep(10);
	w(0xc00c, 0x000000cc);
	w(0xcfd8, 0x00001fff);
	w(0xcfe8, 0x00001fff);
	w(0xc00c, 0x000000c1); msleep(100);
	w(0xc010, 0x00000068);
	w(0xc014, 0x00000087);
	w(0xc028, 0x00000060);
	w(0xcfd8, 0x00001fff);
	w(0xcfe8, 0x00001fff); msleep(5);
	w(0xcfdc, 0x00000081);
}

static bool mst_push(u32 word, bool errchk);

static void i2c_play_stream(void)
{
	struct file *f;
	char *buf;
	loff_t pos = 0;
	long n;
	u32 words = 0, failed = 0, lines = 0;

	if (!i2cplay || !*i2cplay)
		return;
	buf = (char *)__get_free_page(GFP_KERNEL);
	if (!buf)
		return;
	f = filp_open(i2cplay, O_RDONLY, 0);
	if (IS_ERR(f)) {
		pci_info(pdev_own, "i2cplay: cannot open %s (err %ld)\n", i2cplay, PTR_ERR(f));
		free_page((unsigned long)buf);
		return;
	}

	while ((n = kernel_read(f, buf, PAGE_SIZE - 1, &pos)) > 0) {
		char *q = buf, *nl;
		long consumed = n;

		buf[n] = '\0';
		if (n == PAGE_SIZE - 1) {
			char *last = NULL;
			long k;

			for (k = n - 1; k >= 0; k--)
				if (buf[k] == '\n') {
					last = buf + k;
					break;
				}

			if (!last)
				break;
			consumed = last - buf + 1;
			pos -= n - consumed;
		}
		buf[consumed] = '\0';
		while (*q) {
			u32 w;

			nl = strchr(q, '\n');
			if (nl)
				*nl = '\0';
			if (*q != '\0' && kstrtouint(q, 16, &w) == 0) {
				if (!mst_push(w, false))
					failed++;
				words++;
			}
			lines++;
			if (!nl)
				break;
			q = nl + 1;
		}
		if (n < PAGE_SIZE - 1)
			break;
		if (words >= 200000u)
			break;
	}
	filp_close(f, NULL);
	free_page((unsigned long)buf);
	pci_info(pdev_own, "i2cplay: replayed %u framed word(s) in %u line(s) from %s (%u transaction(s) not acknowledged) (notes/536)\n",
		words, lines, i2cplay, failed);
}
static bool mst_push(u32 word, bool errchk)
{
	int t;
	u32 st = 0;

	for (t = 0; t < 1000; t++) {
		st = rd(0xc008);
		if (st == 0xffffffffu)
			return false;
		if (!(st & 0x880))
			break;
	}
	if (st & 0x880)
		return false;
	if (i2cw)
		pci_info(pdev_own, "I2CW %06x = %08x\n", 0xc000, word);
	tw(0xc000, word);
	for (t = 0; t < 5000; t++) {
		st = rd(0xc008);
		if (st == 0xffffffffu)
			return false;
		if (st & 0x40)
			break;
	}
	if (!(st & 0x40))
		return false;
	if (!errchk)
		return true;
	for (t = 0; t < 1000; t++) {
		st = rd(0xcfe0);
		if (st & 199)
			break;
	}
	tw(0xcfe8, st);
	return !(st & 0x46);
}

static bool fe_write(u8 sla, u8 reg, u8 val)
{
	bool ok;

	i2c_recover();
	tw(0xcfe8, 0x1fff);
	if (!i2c_wait_idle())
		return false;
	ok = mst_push(sla | 0x100, true);
	ok = mst_push(reg, false) && ok;
	ok = mst_push((u32)val | 0x200, false) && ok;
	if (!ok)
		pci_warn(pdev_own, "i2c: %02x reg %02x = %02x did NOT complete (engine error word 0xcfe0 = %08x)\n",
			 sla, reg, val, rd(0xcfe0));
	return ok;
}

static int fe_read_dbg;
module_param(fe_read_dbg, int, 0444);
MODULE_PARM_DESC(fe_read_dbg, "1 = on the FIRST timeout for each slave:register, print 0xc008, 0xcfe0 and 0xc000 (notes/739). Once per pair by design: the census does 96 reads and a flood would erase the answer it is carrying.\n");

static bool fe_read_told(u8 sla, u8 reg)
{
	static struct { u8 sla, reg; } seen[64];
	static unsigned n;
	unsigned i;

	for (i = 0; i < n; i++)
		if (seen[i].sla == sla && seen[i].reg == reg)
			return true;
	if (n < ARRAY_SIZE(seen)) {
		seen[n].sla = sla; seen[n].reg = reg; n++;
	}
	return false;
}

static int fe_read(u8 sla, u8 reg, u8 *out)
{
	u32 v;
	int t;
	const char *step = NULL;

	tw(0xcfe8, 0x1fff);

	if (!i2c_wait_idle())
		step = "wait idle";
	else if (!mst_push(sla | 0x100, true))
		step = "push addr W";
	else if (!mst_push(0x00, false))
		step = "push 0x00";
	else if (!mst_push((u32)reg | 0x200, false))
		step = "push reg|0x200";
	else if (!mst_push(sla | 0x100, true))
		step = "push addr W again";
	else if (!mst_push(reg, false))
		step = "push reg";
	else if (!mst_push(sla | 0x101, true))
		step = "push addr R";
	else if (!mst_push(0x200, false))
		step = "push 0x200";
	if (step) {
		u32 err = rd(0xcfe0), st_after;

		tw(0xcfe8, err);
		tw(0xcfe8, 0x1fffu);
		msleep(1);
		st_after = rd(0xc008);
		if (fe_read_dbg && !fe_read_told(sla, reg))
			pci_info(pdev_own, "fe_read %02x:%02x failed at step '%s': 0xc008 = %08x, 0xcfe0 = %08x -> after clear+rearm 0xc008 = %08x (%s)\n",
				 sla, reg, step, rd(0xc008), err, st_after,
				 (st_after & 0x40) ? "completion bit present" : "STUCK: 0x40 completion never arrives, so every later push fails");
		return -1;
	}
	for (t = 0; t < 5000; t++) {
		v = rd(0xc008);
		if (v == 0xffffffffu)
			return -1;
		if ((v & 0x410) == 0) {
			*out = (u8)rd(0xc000);
			return 0;
		}
	}

	if (fe_read_dbg && !fe_read_told(sla, reg))
		pci_info(pdev_own, "fe_read %02x:%02x timed out after 5000 polls: 0xc008 = %08x (busy/err bits 0x410 set), 0xcfe0 = %08x, data 0xc000 = %08x\n",
			 sla, reg, v, rd(0xcfe0), rd(0xc000));
	return -1;
}

static int engine_serviceable(const char *stage)
{
	u32 st = rd(0xc008);

	if (st == 0xffffffffu || st == 0xdeadabba) {
		pci_err(pdev_own, "i2c: engine 1 status 0xc008 = %08x at the %s point: the page is not answering, refusing to touch the front end (probe.c:7885 wording)\n",
			st, stage);
		return -EIO;
	}
	i2c_recover();
	if (rd(0xc008) == 0xffffffffu) {
		pci_err(pdev_own, "i2c: engine 1 died during hwinit at the %s point, refusing to continue\n", stage);
		return -EIO;
	}
	pci_info(pdev_own, "i2c: engine 1 serviceable at the %s point, 0xc008 = %08x 0xb008 = %08x (engineidle baseline form, probe.c:7842)\n",
		 stage, rd(0xc008), rd(0xb008));
	return 0;
}

static int fetable = 1;
module_param(fetable, int, 0444);
MODULE_PARM_DESC(fetable, "1 (default) = apply the FUN_0005c650 front end the vendor uses for subsystem byte 0x17, our card: GPIO phases 0xe004 = 0002c008 then 0002c048 (bits 17 AND 6 left SET), slave 0x98 reg 0x20 = 1, the 26-write payload to slave 0x88 (7-bit 0x44) ending with the crossbar-5 composite input select (reg 0x02 = 0x40, reg 0x06 = 0x42), then the ROUTE write 0xe004 = shadow | 0x08. Pass N switched the prototype block that does this off and the prototype went into M0's exact dead state. 2 = the 36-entry FUN_0005c2a0 table instead, which belongs to subsystem 0x13: measured on this card, 1 transfer of 36 completed and 0x9A/0x4C/0x68 all failed with 0xcfe0 = 00000801. 0 = neither.");

static int d94map = 1;
module_param(d94map, int, 0444);
MODULE_PARM_DESC(d94map, "1 (default) = read back slave 0x94 registers 0x00-0x1f (and the 0x98 gate registers) after bring-up and print them in the same layout as the probe's d94 POST dump, so the two drivers' front-end maps can be compared register by register. Note 467: pass K captured with twinit/twin/pamp/mstprobe/mstinit2/exp98 off, but on a WARM boot, so part of its map was inherited state - the map is the thing to compare, not the knob list.");

static int d94pre;
module_param(d94pre, int, 0444);
MODULE_PARM_DESC(d94pre, "1 = ALSO dump the slave 0x94 map (and the 0x98 gate registers) BEFORE any front-end write, notes/538: the i2cplay A/B control needs to know what the pass inherited. rmmod does not power-cycle the I2C chips, so on a warm repeat an 'i2cplay off' pass can still capture merely because an earlier pass left the TW9990 programmed - the PRE map is what separates 'the bus traffic is load-bearing live' from 'the decoder state is sticky'. Read-only, but a cold boot pays several seconds of failed reads for it. Default 0.");

static void fe_map_dump(const char *tag)
{
	int r, q, ok = 0, fail = 0;
	char line[128];
	int k;
	u8 v;

	if (!d94map)
		return;
	for (r = 0; r < 32; r += 8) {
		k = 0;
		for (q = 0; q < 8; q++) {
			if (fe_read(0x94, (u8)(r + q), &v) == 0) {
				ok++;
				k += snprintf(line + k, sizeof line - k, " %02x", v);
			} else {
				fail++;
				k += snprintf(line + k, sizeof line - k, " --");
			}
		}
		pci_info(pdev_own, "d94 %s %02x-1f[%02x-%02x]: %s\n", tag, r, r, r + 7, line);
	}
	pci_info(pdev_own, "d94 %s: %d register(s) read, %d read failure(s)\n", tag, ok, fail);
	{
		static const u8 regs98[] = { 0x01, 0x11, 0x21 };
		int i;

		for (i = 0; i < ARRAY_SIZE(regs98); i++)
			if (fe_read(0x98, regs98[i], &v) == 0)
				pci_info(pdev_own, "d98 %s: reg %02x = %02x\n", tag, regs98[i], v);
	}
}

static int d88steps;
module_param(d88steps, int, 0444);
MODULE_PARM_DESC(d88steps, "1 = notes/498: probe slave 0x88 for presence (one read of reg 0x01) at each sub-step of M0's front end - after the GPIO bit-6 wake pulse, after the 14-entry 0x94 table, and after twin/twinit/pamp. The probe-localized answer is that the crossbar appears on the bus DURING the t94 sub-block (deaf after hwchoreo, present right after t94 in pass 180944), and M0 has the same steps; this asks where M0's chip appears.");

static void sunit_series(const char *where, int rounds)
{
	static const u32 cells[] = { 0x70d0, 0x70d4, 0x70dc,
				     0x6004, 0x6008, 0x600c, 0x6014, 0x6018, 0x601c,
				     0x6020, 0x8168,
				     0x7004, 0x7008, 0x700c, 0x7014, 0x7018, 0x701c,
				     0x7020, 0x818c };
	int round;

	pci_info(pdev_own, "sunit: stream-unit series %s, cap %d read(s), %d round(s) of %u cell(s)%s\n",
		 where, sunit, rounds, (unsigned int)ARRAY_SIZE(cells), rounds > 1 ? ", 1 s apart" : "");
	for (round = 0; round < rounds && sunit_reads < sunit; round++) {
		size_t i;

		pci_info(pdev_own, "sunit round %d:\n", round + 1);
		for (i = 0; i < ARRAY_SIZE(cells) && sunit_reads < sunit; i++) {
			u32 v = rd(cells[i]);

			sunit_reads++;
			pci_info(pdev_own, "sunit %06x = %08x\n", cells[i], v);
		}
		if (rounds > 1)
			msleep(1000);
	}
	pci_info(pdev_own, "sunit: %d of %d permitted read(s) used\n", sunit_reads, sunit);
}

static void probe88_step(const char *after)
{
	u8 v = 0xee;
	int ok = (fe_read(0x88, 0x01, &v) == 0);

	pci_info(pdev_own, "d88step after %s: slave 0x88 %s, reg 01 = %02x\n", after,
		 ok ? "IS ON THE BUS" : "still deaf", v);
}

static void dump88(u8 addr, const char *when)
{
	static const u16 ranges[][2] = { { 0x00, 0x1f }, { 0x20, 0x2f },
					 { 0x40, 0x5f }, { 0x60, 0x6f } };
	int r, q;

	pci_info(pdev_own, "d88: read-only census of slave 0x%02x %s\n", addr, when);
	for (r = 0; r < (int)ARRAY_SIZE(ranges); r++) {
		char buf[128];
		int p = 0, ok = 0;

		for (q = ranges[r][0]; q <= ranges[r][1]; q++) {
			u8 v = 0xee;

			if (fe_read(addr, (u8)q, &v) == 0)
				ok++;
			p += scnprintf(buf + p, sizeof buf - p, "%02x ", v);
		}
		pci_info(pdev_own, "d88 %02x-%02x (%s): %s\n", ranges[r][0], ranges[r][1],
			 (ok == ranges[r][1] - ranges[r][0] + 1) ? "all" : "partial", buf);
	}
}

static int fe88_early = 1;
module_param(fe88_early, int, 0444);
MODULE_PARM_DESC(fe88_early, "1 (default) = the FUN_0005c650 block writes its slave 0x88 payload where the vendor puts it, inside fe_bringup. 0 = skip those payload writes there and keep only the GPIO phases, slave 0x98 reg 0x20 and the ROUTE write, so the crossbar is programmed once - by fe88_late, late. notes/539: OP and PP capture with the block applied twice (early and late); this asks whether the early application carries any weight at all, which decides what the shipped driver does. 0 without fe88_late is a crossbar that is never programmed.");

static int d88x;
module_param(d88x, int, 0444);
MODULE_PARM_DESC(d88x, "Census this ONE extra slave after 0x88, e.g. 0x98=152 (notes/741). Off by default and deliberately not part of d88: addressing a slave that does not answer leaves the I2C engine unable to complete anything for the rest of the load, so the census of 0x88 would read placeholders and VIDIOC_S_INPUT would stop working. Take it last, on a load you do not mind losing.\n");

static int diag;
module_param(diag, int, 0444);
MODULE_PARM_DESC(diag, "Category B (notes/724). 0 (default) = the per-250 ms observer lines stay quiet: `m1 watch` (ring state) and `m1 audio` (the scratch-buffer observer), which were the bulk of the log and were erasing the ring - two minutes of streaming made this morning's input-write evidence unreadable. 1 = they print, as every pass since note 462 has had them. Nothing else is gated: the STREAMON/STREAMOFF summaries, the m1 input proof, the write census, the frontier/payload honesty figures, the pcm tap report and every verdict still print, and a full summary is printed at unload regardless.\n");
static int svid;
module_param(svid, int, 0444);
MODULE_PARM_DESC(svid, "notes/716. Input select applied AFTER the certified composite block, never instead of it: 5 = slave 0x88 reg 0x02=0x40 reg 0x06=0x42, 6 = reg 0x02=0x54 reg 0x06=0x40 (FUN_00064650, pseudo 50093-50104). 0 (default) = leave the certified composite routing alone. The vendor also read-modifies FPGA 0xe004 for the analog audio mux on an input change; this does NOT touch it (fe_gpio stays off, notes/463/466), so svid is a video-route experiment and audio may stay on composite. A plain reload restores the card - no reset involved.\n");
static int fe88_late;
module_param(fe88_late, int, 0444);
MODULE_PARM_DESC(fe88_late, "1 = after the front-end block, immediately before the BAM/VI ladder, re-apply the 12 crossbar writes that notes/538 proved sufficient (03=a2 05=01 08=14 09=f2 0a=0b 0b=d2 19=de 1a=0f 1b=00 28=0e 29=03 2d=07). 2 = the vendor's full 26-write payload in the certified order instead. 3 = the 7 writes notes/539 is left with once group B (09/0a/0b), 29 and 2d are removed - 03=a2 05=01 08=14 19=de 1a=0f 1b=00 28=0e. 4 = the 4 writes pass UU showed to be sufficient - 03=a2 19=de 1a=0f 28=0e, one per axis: 03 the ring, 28 the fields, 1a the colour, 19 the completion rate - and the shape M4's per-input tables start from. 5 = the 10 writes pass WC measured to be sufficient AND packed - 03=a2 05=01 08=14 0b=d2 19=de 1a=0f 1b=00 28=0e 29=03 2d=07 - the trimmed configuration in the certified format. Modes 3 and 4 both drop group B, so they deliver the TAGGED payload format (4-byte `00 ff nn 00` line tags, 1436 data bytes per line) instead of the packed format the certified recipe produces; only modes 1, 2 and 5 have been measured packed, and `0b=d2` is the write that holds it (notes/539). 0 (default) = nothing, which is every pass up to notes/538 and still leaves M0 dead without i2cplay=. This is the in-driver form of what the replay was doing, and it is the object M4 extends per input.");

static const u8 fe88_min[][2] = {
	{ 0x03, 0xa2 }, { 0x05, 0x01 }, { 0x08, 0x14 }, { 0x09, 0xf2 },
	{ 0x0a, 0x0b }, { 0x0b, 0xd2 }, { 0x19, 0xde }, { 0x1a, 0x0f },
	{ 0x1b, 0x00 }, { 0x28, 0x0e }, { 0x29, 0x03 }, { 0x2d, 0x07 },
};

static const u8 fe88_min7[][2] = {

	{ 0x03, 0xa2 }, { 0x05, 0x01 }, { 0x08, 0x14 }, { 0x19, 0xde },
	{ 0x1a, 0x0f }, { 0x1b, 0x00 }, { 0x28, 0x0e },
};

static const u8 fe88_min4[][2] = {

	{ 0x03, 0xa2 }, { 0x19, 0xde }, { 0x1a, 0x0f }, { 0x28, 0x0e },
};

static const u8 fe88_min10[][2] = {

	{ 0x03, 0xa2 }, { 0x05, 0x01 }, { 0x08, 0x14 }, { 0x0b, 0xd2 },
	{ 0x19, 0xde }, { 0x1a, 0x0f }, { 0x1b, 0x00 }, { 0x28, 0x0e },
	{ 0x29, 0x03 }, { 0x2d, 0x07 },
};

static void fe88_late_apply(const char *where)
{	static const u8 full[][2] = {
		{ 0x06, 0x00 }, { 0x03, 0xa2 }, { 0x05, 0x01 }, { 0x08, 0x14 },
		{ 0x09, 0xf2 }, { 0x0a, 0x0b }, { 0x0b, 0xd2 }, { 0x19, 0xde },
		{ 0x1a, 0x0f }, { 0x1b, 0x00 }, { 0x28, 0x0e }, { 0x29, 0x03 },
		{ 0x2d, 0x07 }, { 0x2f, 0x06 }, { 0x4c, 0x0d }, { 0x55, 0x00 },
		{ 0x6b, 0x26 }, { 0x6c, 0x36 }, { 0x6d, 0xf0 }, { 0x6e, 0x28 },
		{ 0x06, 0x80 }, { 0x6f, 0x98 }, { 0x64, 0x55 }, { 0x06, 0x80 },
		{ 0x02, 0x40 }, { 0x06, 0x42 },
	};
	const u8 (*tab)[2];
	size_t n, q;
	int done = 0, bad = 0;

	if (!fe88_late)
		return;
	if (fe88_late == 2) {
		tab = full;
		n = ARRAY_SIZE(full);
	} else if (fe88_late == 3) {
		tab = fe88_min7;
		n = ARRAY_SIZE(fe88_min7);
	} else if (fe88_late == 4) {
		tab = fe88_min4;
		n = ARRAY_SIZE(fe88_min4);
	} else if (fe88_late == 5) {
		tab = fe88_min10;
		n = ARRAY_SIZE(fe88_min10);
	} else {
		tab = fe88_min;
		n = ARRAY_SIZE(fe88_min);
	}
	for (q = 0; q < n; q++)
		if (fe_write(0x88, tab[q][0], tab[q][1]))
			done++;
		else
			bad++;
	pci_info(pdev_own, "fe88_late: %zu crossbar write(s) to slave 0x88 applied %s (mode %d): %d completed, %d did not (notes/538)\n",
		 n, where, fe88_late, done, bad);

}

static int routefix;
module_param(routefix, int, 0444);
MODULE_PARM_DESC(routefix, "1 = at the top of front-end bring-up, re-arm the FPGA analog path the way the vendor's mode-change path does: write slave 0x98 reg 0x24 = 1 (path ENABLE) and pulse reg 0x21 0 then 1 with 50 ms between the edges. notes/540: passes XA/XB (m0-155120/m0-155241) showed gateclose=1 reproduces the handover death, and XC/XD (m0-160111/m0-160231) showed that after such a pass NOTHING captures any more that boot - even a plain control pass with no gateclose at all, with reg 0x21 sitting open at 01 in both PRE and POST. So either closing that path latches the FPGA down in a way the register level cannot undo, or the card wandered into its own failure mode. routefix is the cheap attempt at the undo; if it works, it is also the missing step for cards that arrive gated off. Default 0.");

static void exp_gate(int value);

static void eeprom_dump(void);

static int fe_bringup(void)
{
	static const u8 t94tab[][2] = {
		{ 0x03, 0x4e }, { 0x04, 0x44 }, { 0x07, 0x00 }, { 0x0a, 0x00 },
		{ 0x0b, 0x00 }, { 0x0c, 0x00 }, { 0x0d, 0x00 }, { 0x1c, 0xc0 },
		{ 0x04, 0x46 }, { 0x09, 0x42 }, { 0x0e, 0x05 }, { 0x0f, 0x05 },
		{ 0x18, 0x00 }, { 0xff, 0xff },
	};

	static const u8 twtab[][2] = {
		{ 0x02, 0x40 }, { 0x03, 0xa0 }, { 0x0d, 0x00 },
		{ 0x1a, 0x0a }, { 0x25, 0xb8 }, { 0x2d, 0x1c },
	};
	size_t i;
	int fails = 0;
	u8 v1c = 0xee, v03 = 0xee, r02 = 0xee;

	if (engine_serviceable("front-end") < 0)
		return -EIO;
	if (routefix) {

		if (!fe_write(0x98, 0x24, 0x01))
			pci_warn(pdev_own, "routefix: the 0x98 reg 0x24 = 1 path-ENABLE write did not complete\n");
		exp_gate(0);
		msleep(50);
		exp_gate(1);
		msleep(50);
		pci_info(pdev_own, "routefix: 0x98 reg 0x24 = 1 written and reg 0x21 pulsed 0 then 1 with 50 ms edges, before anything else (notes/540)\n");
	}
	tw(0xe004, gpio_wr_shadow & ~0x40u);
	gpio_wr_shadow &= ~0x40u;
	msleep(50);
	tw(0xe004, gpio_wr_shadow | 0x40u);
	gpio_wr_shadow |= 0x40u;
	msleep(50);
	pci_info(pdev_own, "t94: decoder wake pulse done, 0xe004(shadow) = %08x, 0xfe0 = %08x 0xe000 = %08x\n",
		 gpio_wr_shadow, rd(0xfe0), rd(0xe000));
	if (d88steps)
		probe88_step("the GPIO bit-6 wake pulse");
	if (fe_twin) {

		if (fe_write(0x94, 0x02, 0x40))
			pci_info(pdev_own, "fe_twin: slave 0x94 reg 0x02 = 0x40 (IN_FORM, composite on MUX0), the certified step before the upstream table\n");
		else
			pci_warn(pdev_own, "fe_twin: the 0x94 reg 0x02 write did not complete\n");
		msleep(10);
	}
	if (twinit) {
		for (i = 0; i < ARRAY_SIZE(twtab); i++) {
			if (!fe_write(0x94, twtab[i][0], twtab[i][1]))
				fails++;
			msleep(10);
		}
		pci_info(pdev_own, "twinit=%d: upstream TW9990 init written BEFORE the vendor table, so 0x03 still ends at 4e (note 467: the runner baseline the certified passes run does set twinit=1, and this table's values match a capturing pass's map at 06=a0 08=60 15=88 1a=0a)\n", twinit);
	} else {
		pci_info(pdev_own, "twinit=0: skipping the upstream TW9990 init. NOTE (466): this is a deviation from the certified recipe, not a certified fact - the runner baseline that every certified pass runs sets twinit=1, and only my note 456 reading of the parameter string said otherwise.\n");
	}
	for (i = 0; i < ARRAY_SIZE(t94tab); i++) {
		if (!fe_write(0x94, t94tab[i][0], t94tab[i][1]))
			fails++;
		msleep(10);
	}
	pci_info(pdev_own, "t94: vendor 14-entry table to slave 0x94 done, %d transfer(s) incomplete (TW-verified values, spec 457 s8)\n",
		 fails);
	if (d88steps)
		probe88_step("the 14-entry 0x94 table");
	if (fe_pamp) {
		int pf = 0;

		if (!fe_write(0x98, 0x11, 0xff))
			pf++;
		msleep(10);
		if (!fe_write(0x98, 0x01, 0x00))
			pf++;
		msleep(10);
		pci_info(pdev_own, "fe_pamp: proc-amp commands {98 11 ff} {98 01 00} done, %d transfer(s) incomplete\n", pf);
	}

	if (d88steps)
		probe88_step("twin/twinit/pamp");
	if (fetable == 1) {
		static const u8 c650_tab[][4] = {
		{ 0x98, 0x20, 0x01, 0 }, { 0x88, 0x06, 0x00, 0 }, { 0x88, 0x03, 0xa2, 0 }, { 0x88, 0x05, 0x01, 0 },
		{ 0x88, 0x08, 0x14, 0 }, { 0x88, 0x09, 0xf2, 0 }, { 0x88, 0x0a, 0x0b, 0 }, { 0x88, 0x0b, 0xd2, 0 },
		{ 0x88, 0x19, 0xde, 0 }, { 0x88, 0x1a, 0x0f, 0 }, { 0x88, 0x1b, 0x00, 0 }, { 0x88, 0x28, 0x0e, 0 },
		{ 0x88, 0x29, 0x03, 0 }, { 0x88, 0x2d, 0x07, 0 }, { 0x88, 0x2f, 0x06, 0 }, { 0x88, 0x4c, 0x0d, 0 },
		{ 0x88, 0x55, 0x00, 0 }, { 0x88, 0x6b, 0x26, 0 }, { 0x88, 0x6c, 0x36, 0 }, { 0x88, 0x6d, 0xf0, 0 },
		{ 0x88, 0x6e, 0x28, 0 }, { 0x88, 0x06, 0x80, 0 }, { 0x88, 0x6f, 0x98, 0 }, { 0x88, 0x64, 0x55, 0 },
		{ 0x88, 0x06, 0x80, 0 }, { 0x88, 0x02, 0x40, 0 }, { 0x88, 0x06, 0x42, 0 },
		};
		size_t q;
		int done = 0, bad = 0, skip = 0;

		tw(0xe004, 0x0002c008u);
		msleep(50);
		tw(0xe004, 0x0002c048u);
		msleep(50);
		for (q = 0; q < ARRAY_SIZE(c650_tab); q++) {
			if (!fe88_early && c650_tab[q][0] == 0x88) {
				skip++;
				continue;
			}
			if (fe_write(c650_tab[q][0], c650_tab[q][1], c650_tab[q][2]))
				done++;
			else
				bad++;
			if (c650_tab[q][3])
				msleep(c650_tab[q][3]);
		}
		tw(0xe004, 0x0002c048u);
		pci_info(pdev_own, "c650: vendor front end for subsystem 0x17 applied (slave 0x98 reg 0x20 = 1, then the slave 0x88 payload ending with the crossbar-5 composite select reg 02=40 reg 06=42): %d transfer(s) completed, %d did not\n",
			 done, bad);
		if (skip)
			pci_info(pdev_own, "c650: fe88_early=0, so %d slave 0x88 payload write(s) were skipped here - the GPIO phases, 0x98 reg 0x20 and the ROUTE write still ran, and the crossbar gets programmed only by fe88_late (notes/539)\n",
				 skip);
		{
			u8 v;

			if (fe_read(0x88, 0x0c, &v) == 0)
				pci_info(pdev_own, "c650: slave 88 answers, reg 0c = %02x (the prototype checks the same register in the same block)\n", v);
			else
				pci_info(pdev_own, "c650: slave 88 does NOT answer reg 0c, while the prototype reads it back fine - a real difference, worth chasing\n");
		}
	if (d88) {
		int dix;

		dump88(0x88, "after the front-end block");
		for (dix = 1; dix < d88times; dix++)
			dump88(0x88, "repeat");
	}
	} else if (fetable == 2) {

static const u8 fe_tab[][4] = {
		{ 0x98, 0x1B, 0x01, 15 }, { 0x9A, 0xFF, 0x80, 0 }, { 0x9A, 0xF4, 0x80, 1 }, { 0x9A, 0xF5, 0x7C, 0 },
		{ 0x9A, 0xF8, 0x4C, 0 }, { 0x9A, 0xF9, 0x64, 0 }, { 0x9A, 0xFA, 0x6C, 0 }, { 0x9A, 0xFB, 0x68, 0 },
		{ 0x9A, 0xFD, 0x44, 0 }, { 0x68, 0xC0, 0x03, 0 }, { 0x9A, 0x01, 0x06, 0 }, { 0x9A, 0x02, 0xF2, 0 },
		{ 0x9A, 0x03, 0x94, 0 }, { 0x9A, 0x05, 0x28, 0 }, { 0x9A, 0x06, 0xA0, 0 }, { 0x9A, 0x0C, 0x42, 0 },
		{ 0x9A, 0x15, 0x80, 0 }, { 0x9A, 0x19, 0x83, 0 }, { 0x9A, 0x33, 0x40, 0 }, { 0x9A, 0xDD, 0xA0, 0 },
		{ 0x4C, 0xB5, 0x01, 0 }, { 0x4C, 0xC3, 0x80, 0 }, { 0x4C, 0xCF, 0x03, 0 }, { 0x68, 0x3E, 0x69, 0 },
		{ 0x68, 0x3F, 0x46, 0 }, { 0x68, 0x4E, 0x7E, 0 }, { 0x68, 0x4F, 0x42, 0 }, { 0x68, 0x02, 0x03, 0 },
		{ 0x68, 0x57, 0xA3, 0 }, { 0x68, 0x58, 0x07, 0 }, { 0x68, 0x83, 0xFC, 0 }, { 0x68, 0x84, 0x03, 0 },
		{ 0x68, 0x85, 0x10, 0 }, { 0x68, 0x86, 0x9B, 0 }, { 0x68, 0x89, 0x03, 0 }, { 0x68, 0x9B, 0x03, 0 },
		};

		size_t q;
		int done = 0, bad = 0;

		for (q = 0; q < ARRAY_SIZE(fe_tab); q++) {
			if (fe_write(fe_tab[q][0], fe_tab[q][1], fe_tab[q][2]))
				done++;
			else
				bad++;
			if (fe_tab[q][3])
				msleep(fe_tab[q][3]);
		}
		pci_info(pdev_own, "fetable=2: the 36-entry 0x13 table again (slaves 0x98/0x9A/0x4C/0x68): %d completed, %d did not - measured 1 of 36 in run m0-145309\n",
			 done, bad);
	} else {
		pci_info(pdev_own, "fetable=0: no front-end table beyond the 0x94 one - the pass-N ablation, kept as a switch so this can be removed again from the M0 side\n");
	}

	if (!fe_write(0x98, 0x11, 0xff))
		fails++;
	msleep(10);
	if (!fe_write(0x98, 0x01, 0x00))
		fails++;
	msleep(10);

	if (!fe_write(0xE0, 0x0d, 0xe4))
		pci_info(pdev_own, "e0beat: {E0 0D E4} did not complete (probe.c:6796 tolerates this)\n");
	msleep(300);

	if (fe_read(0x94, 0x1c, &v1c) != 0) {
		pci_err(pdev_own, "i2c: the first read of slave 0x94 after the bring-up failed - the engine or bus is not serviceable this early (note 456 s4), refusing to start a capture that can only be flat\n");
		return -EIO;
	}
	if (fe_read(0x94, 0x03, &v03) != 0)
		v03 = 0xee;
	if (fe_read(0x94, 0x02, &r02) != 0)
		r02 = 0xee;
	pci_info(pdev_own, "d94 POST: 0x94 reg 1c = %02x (the certified POST map says c0), reg 03 = %02x (POST says 4e; the flat-capture story points here, S-OPEN 2), reg 02 = %02x (IN_FORM, 40 during a real capture)\n",
		 v1c, v03, r02);
	if (v1c != 0xc0)
		pci_warn(pdev_own, "i2c: 0x94 reg 1c did not take the table value c0; the front-end map is NOT the certified POST map (spec 457 s8)\n");

	gpio_park_route();
	fe_map_dump("POST");
	if (fails)
		pci_warn(pdev_own, "i2c: %d front-end transfer(s) reported incomplete; continuing, because the vendor tolerates failures on this bus (note 366)\n",
			 fails);
	eeprom_dump();
	return 0;
}

static void exp_gate(int value)
{
	if (!fe_write(0x98, 0x21, (u8)value))
		pci_warn(pdev_own, "i2c: the 0x98 reg 0x21 = %d write did not complete; the analog gate state is unknown\n",
			 value);
}

static const struct m1_tw geom720[] __maybe_unused = {
	{ 0x0140, 0x00860000 },
	{ 0x0144, 0x035600f0 },
	{ 0x0304, 0x02d000f0 },
	{ 0x0300, 0x800020a1 },
	{ 0x0100, 0x00004001 },
	{ 0x0344, 0x00000b40 },
	{ 0x0354, 0x000005a0 },
};

static void vi_start_word_print(u32 v)
{
	pci_info(pdev_own, "VI_MODE 0x0000 = %08x after start (bit 17 RST_ON_ERR self-clears; the certified pass read back d0000000)\n", v);
}

static const struct { u32 off, val; } cgu1_pre[] = {
	{ 0x0130ec, 0x00000001 }, { 0x0130f0, 0x00000001 }, { 0x0130f4, 0x00000001 },
	{ 0x0130f8, 0x00000001 }, { 0x0130fc, 0x00000001 }, { 0x013104, 0x00000001 },
	{ 0x01310c, 0x00000001 }, { 0x013114, 0x00000001 }, { 0x013118, 0x00000001 },
	{ 0x013120, 0x00000001 }, { 0x013124, 0x00000001 }, { 0x013128, 0x00000001 },
	{ 0x01312c, 0x00000001 }, { 0x013130, 0x00000001 }, { 0x013134, 0x00000001 },
	{ 0x013138, 0x00000001 }, { 0x01313c, 0x00000001 },
};

static const struct { u32 off, val; } cgu2_pre[] = {
	{ 0x013200, 0x00000001 }, { 0x013204, 0x00000001 }, { 0x013208, 0x00000001 },
	{ 0x01320c, 0x00000001 }, { 0x013210, 0x00000001 }, { 0x013214, 0x00000000 },
	{ 0x013218, 0x0007f80d }, { 0x01321c, 0x0007f80d }, { 0x013220, 0x0007f825 },
	{ 0x013224, 0x0007f84d }, { 0x013228, 0x0007f80d }, { 0x01322c, 0x0007f84d },
	{ 0x013230, 0x0007f84d }, { 0x013234, 0x0007f84d }, { 0x013238, 0x0007f84d },
	{ 0x01323c, 0x0007f84d }, { 0x013240, 0x0007f84d }, { 0x013244, 0x0007f84d },
	{ 0x013248, 0x0007f84d }, { 0x01324c, 0x0007f80d },
};

static const struct { u32 off, val; } cgu3_pre[] = {
	{ 0x013018, 0x00000001 }, { 0x01301c, 0x00000001 }, { 0x013020, 0x00000001 },
	{ 0x013024, 0x00000001 }, { 0x013028, 0x00000001 }, { 0x01302c, 0x00000001 },
	{ 0x013030, 0x00000001 }, { 0x01304c, 0x00000000 }, { 0x013050, 0x00000000 },
	{ 0x013054, 0x00000000 }, { 0x013058, 0x00000000 }, { 0x01305c, 0x00000000 },
	{ 0x013060, 0x00000000 }, { 0x013064, 0x00000000 }, { 0x013068, 0x00000000 },
	{ 0x013140, 0x00000001 }, { 0x0131f4, 0x00000001 }, { 0x0131f8, 0x00000001 },
	{ 0x0131fc, 0x00000001 },
};

static void cgu_pre(void)
{
	size_t q;
	int n = 0;

	for (q = 0; q < ARRAY_SIZE(cgu1_pre); q++) {
		tw(cgu1_pre[q].off, cgu1_pre[q].val);
		n++;
	}
	for (q = 0; q < ARRAY_SIZE(cgu2_pre); q++) {
		tw(cgu2_pre[q].off, cgu2_pre[q].val);
		n++;
	}
	for (q = 0; q < ARRAY_SIZE(cgu3_pre); q++) {
		tw(cgu3_pre[q].off, cgu3_pre[q].val);
		n++;
	}
	pci_info(pdev_own, "cgu_pre: %d clock/routing words at the certified TW 1494-1550 position, before the doorbell\n", n);
}

static bool mst9c_pre(u8 hi)
{
	tw(0xcfe8, 0x1fff);
	if (!i2c_wait_idle())
		return false;
	return mst_push(0x9c | 0x100, true) && mst_push(0x00, false) &&
	       mst_push((u32)hi | 0x200, false);
}

static bool mst9c_write(u16 reg, u8 val)
{
	i2c_recover();
	if (!mst9c_pre((u8)(reg >> 8)))
		return false;
	tw(0xcfe8, 0x1fff);
	if (!i2c_wait_idle())
		return false;
	return mst_push(0x9c | 0x100, true) && mst_push(reg & 0xff, false) &&
	       mst_push((u32)val | 0x200, false);
}

static bool mst9c_read(u16 reg, u8 *out)
{
	u32 v;
	int t;

	i2c_recover();
	if (!mst9c_pre((u8)(reg >> 8)))
		return false;
	tw(0xcfe8, 0x1fff);
	if (!i2c_wait_idle())
		return false;
	if (!mst_push(0x9c | 0x100, true) || !mst_push(reg & 0xff, false) ||
	    !mst_push(0x9c | 0x101, true) || !mst_push(0x200, false))
		return false;
	for (t = 0; t < 5000; t++) {
		v = rd(0xc008);
		if (v == 0xffffffffu)
			return false;
		if ((v & 0x410) == 0)
			break;
	}
	*out = (u8)rd(0xc000);
	return true;
}

static bool mst9c_addr(u16 reg)
{
	tw(0xcfe8, 0x1fff);
	if (!i2c_wait_idle())
		return false;
	return mst_push(0x9c | 0x100, true) && mst_push(0x00, false) &&
	       mst_push((u32)(u8)(reg >> 8) | 0x200, false);
}

static bool mst9c1_read(u16 reg, u8 *out)
{
	u32 v;
	int t;

	i2c_recover();
	if (!mst9c_addr(reg))
		return false;
	tw(0xcfe8, 0x1fff);
	if (!i2c_wait_idle())
		return false;
	if (!mst_push(0x9c | 0x100, true) || !mst_push(reg & 0xff, false) ||
	    !mst_push(0x9c | 0x101, true) || !mst_push(0x200, false))
		return false;
	for (t = 0; t < 5000; t++) {
		v = rd(0xc008);
		if (v == 0xffffffffu)
			return false;
		if ((v & 0x410) == 0)
			break;
	}
	*out = (u8)rd(0xc000);
	return true;
}

static int mst9c_cmp;
module_param(mst9c_cmp, int, 0444);
MODULE_PARM_DESC(mst9c_cmp, "1 = read a few of the certified recipe's 0x9c registers twice, once with our split address transaction and once with the vendor's single three-byte address write, and print both. Asked and answered on hardware: all six agree, and the recipe's own write-then-read of page 00 offset 0e reads back 48 after a write of 48 and 4c after a write of 4c, so this device tolerates the split shape and the recipe was never landing wrong. Off by default now; the EEPROM needed one transaction because of its own auto-incrementing word address.");

static int mst_adc = 1;
module_param(mst_adc, int, 0444);
MODULE_PARM_DESC(mst_adc, "1 (default) = at bind, read the MST3367 ADC counters (page 0 registers 0xe7, 0xe8, 0xe9, 0x1e, 0x1f), the colour-range pair (page 0 0xab, page 2 0x4a) and the configuration register (page 0 0x4), twice about 100 ms apart, and print them. Read-only: a moving counter means the ADC is counting under our bring-up, a still one means it is not configured by it. 0 = skip.");

static void mst9c_adc_probe(void)
{

	static const u16 regs[] = { 0x00e7, 0x00e8, 0x00e9, 0x001e, 0x001f, 0x00ab, 0x0004, 0x024a,
				  0x0054, 0x000e };
	u8 first[ARRAY_SIZE(regs)], second[ARRAY_SIZE(regs)];
	bool moved = false;
	size_t i;

	if (!mst_adc)
		return;
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		if (!mst9c_read(regs[i], &first[i]))
			first[i] = 0xff;
	msleep(100);
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		second[i] = first[i];
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (!mst9c_read(regs[i], &second[i]))
			second[i] = 0xff;
		if (second[i] != first[i])
			moved = true;
	}
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		pci_info(pdev_own, "mst adc: page %02x reg %02x read %02x then %02x%s\n",
			 regs[i] >> 8, regs[i] & 0xff, first[i], second[i],
			 first[i] == second[i] ? "" : " (changed)");
	pci_info(pdev_own, "mst adc: control reads page 0 reg 54 = %02x and page 0 reg 0e = %02x; the certified recipe expects 30 and 40, so zeros here would mean the read path is at fault rather than the ADC being dark\n",
		 first[8], first[9]);
	pci_info(pdev_own, "mst adc: horizontal total would read %02x%02x%02x if the split is e7 e8 e9; the vendor saw ht 10504 (0x2908) on a SNES VGA signal. %s\n",
		 first[0], first[1], first[2],
		 moved ? "At least one register moved between samples, so the ADC is doing something under our bring-up."
		 : "Nothing moved in 100 ms, which is consistent with our analog bring-up leaving the ADC unconfigured.");
}

static int mst_adc_pulse;
module_param(mst_adc_pulse, int, 0444);
MODULE_PARM_DESC(mst_adc_pulse, "0 (default) = do not touch the digital front end. 1 = replay the measurement half of the vendor's auto-phase routine on slave 0x9c: zero page 0 0x1e and 0x1f, pulse 0xe0 to 0x80 then 0x40 then 0, and read 0xe6-0xe9 before and after, printing both. Writes only to a chip our read probe showed to be dark.");

static void mst9c_adc_pulse(void)
{
	u8 before[4], after[4];
	static const u16 cnt[4] = { 0x00e6, 0x00e7, 0x00e8, 0x00e9 };
	size_t i;

	if (!mst_adc_pulse)
		return;
	for (i = 0; i < 4; i++)
		before[i] = mst9c_read(cnt[i], &before[i]) ? before[i] : 0xff;
	mst9c_write(0x001e, 0);
	mst9c_write(0x001f, 0);
	mst9c_write(0x00e0, 0);
	msleep(20);
	mst9c_write(0x00e0, 0x80);
	msleep(20);
	mst9c_write(0x00e0, 0x40);
	msleep(100);
	for (i = 0; i < 4; i++)
		after[i] = mst9c_read(cnt[i], &after[i]) ? after[i] : 0xff;
	mst9c_write(0x00e0, 0);

	{
		int row;

		for (row = 0; row < 3; row++) {
			char buf[4 * 16 + 1];
			int n = 0;

			for (i = 0; i < 16; i++) {
				u8 v;
				u16 r = 0x00d0 + row * 16 + i;

				if (!mst9c_read(r, &v))
					v = 0xff;
				n += scnprintf(buf + n, sizeof(buf) - n, " %02x", v);
			}
			pci_info(pdev_own, "mst adc window: page 0 %02x-%02x:%s\n",
				 0x00d0 + row * 16, 0x00d0 + row * 16 + 15, buf);
		}
	}
	pci_info(pdev_own, "mst adc pulse: counters before %02x %02x %02x %02x, after %02x %02x %02x %02x (page 0 e6 e7 e8 e9). %s\n",
		 before[0], before[1], before[2], before[3], after[0], after[1], after[2], after[3],
		 (after[0] || after[1] || after[2] || after[3])
			 ? "Something counted: the ADC reacts to the vendor's measurement sequence."
			 : "Still nothing counted, so the ADC needs configuration we have not recovered yet.");
}

static int mst_adc_phase;
module_param(mst_adc_phase, int, 0444);
MODULE_PARM_DESC(mst_adc_phase, "0 (default) = do not touch the front end. 1 = replay the vendor's auto-phase sweep on slave 0x9c: steps page 0 register 4 through phases 0-0x40 in steps of 4 with a 50 ms dwell, reads the 26-bit counter (page 0 e9&e3, e8, e7, e6) at each, prints every step, then the largest count and the phase that produced it, and restores register 4. Writes only to a chip our read probe showed to be dark.");

static void mst9c_adc_phase(void)
{
	u32 best = 0;
	int best_phase = 0;
	u8 old4 = 0;
	int phase;

	if (!mst_adc_phase)
		return;
	if (!mst9c_read(0x0004, &old4))
		old4 = 0;

	{
		u8 echo0e = 0, back0e = 0, back4 = 0;

		mst9c_write(0x0004, 0x55);
		if (!mst9c_read(0x0004, &back4))
			back4 = 0xff;
		if (mst9c_read(0x000e, &echo0e)) {
			mst9c_write(0x000e, echo0e);
			if (!mst9c_read(0x000e, &back0e))
				back0e = 0xff;
		} else {
			back0e = 0xff;
		}
		pci_info(pdev_own, "mst adc write control: page 0 reg 04 wrote 55 read %02x (%s); page 0 reg 0e wrote its own value %02x and read %02x (%s). If 0e echoes and 04 does not, the writes land but register 4 is not the phase control for this input.\n",
			 back4, back4 == 0x55 ? "echoed" : "did not echo",
			 echo0e, back0e, echo0e == back0e ? "echoed" : "did not echo");
	}
	mst9c_write(0x0004, old4);
	mst9c_write(0x001e, 0);
	mst9c_write(0x001f, 0);
	mst9c_write(0x00e0, 0);
	for (phase = 0; phase <= 0x40; phase += 4) {
		u8 e9 = 0, e8 = 0, e7 = 0, e6 = 0;
		u32 v;

		ktime_t t0;
		s64 window_us;
		u32 rate;

		mst9c_write(0x0004, (u8)(phase << 2));

		mst9c_write(0x00e0, 0x80);
		t0 = ktime_get();
		msleep(50);
		mst9c_write(0x00e0, 0x40);
		window_us = ktime_us_delta(ktime_get(), t0);
		if (!mst9c_read(0x00e9, &e9))
			e9 = 0;
		if (!mst9c_read(0x00e8, &e8))
			e8 = 0;
		if (!mst9c_read(0x00e7, &e7))
			e7 = 0;
		if (!mst9c_read(0x00e6, &e6))
			e6 = 0;
		v = (u32)e6 + ((((u32)(e9 & 3) << 8 | (u32)e8) << 8 | (u32)e7) << 8);
		rate = window_us > 0 ? (u32)(((u64)v * 1000000ULL) / (u64)window_us) : 0;
		pci_info(pdev_own, "mst adc phase: phase 0x%02x count %u over %lld us = %u counts/s (e9 %02x e8 %02x e7 %02x e6 %02x)\n",
			 phase, v, (long long)window_us, rate, e9, e8, e7, e6);
		if (phase == 0 || rate > best) {
			best = rate;
			best_phase = phase;
		}
	}
	mst9c_write(0x00e0, 0);
	mst9c_write(0x0004, old4);
	pci_info(pdev_own, "mst adc phase: largest rate %u counts/s at phase 0x%02x. A clear peak is the sampling phase the vendor would lock; a flat curve across all phases means the ADC sees no signal.\n",
		 best, best_phase);
}

static int mst_dvi;
module_param(mst_dvi, int, 0444);
MODULE_PARM_DESC(mst_dvi, "0 (default) = do not touch the digital path; the card stays on the certified analog route. 1 = bring up the digital input for the DVI connector: route select (slave 0x98 reg 0x20 = 0, the ANALOG route write of fetable is replaced), the MST reset pulse on the FPGA GPIO cell as a read-modify-write, the full FUN_00030ba0 payload on slave 0x9c pages 0/1/2 including the page-2 state machine, the subsys-0x17 tail (0x51 = 0x81, 0xb7 bit 1 clear, GPIO pair), FUN_000163f0's ADC configuration, the vendor's auto-phase search with its winner left applied, and the path-enable writes (0x98 regs 0x24 and 0x25). Writes to the ADC and to the FPGA route and GPIO cells. Levels 12 and 13 remove one register instead of a group: 12 is the full digital bring-up with page 0 register 0x51 left unwritten, and 13 is the tail's slave 0x9c half without it - the pointed test of whether that one write is what takes the counters free-running. Level 14 is level 12 with page 0 0x51 written as 0x21, the vendor's input-2 value for subsystem byte 0x17 (pseudo 17401-17409, notes/750) - input 2 is COMPONENT in notes/21's crossbar numbering, not DVI-D (notes/795); the 0x81 the other levels write is the input-0/1 (HDMI/DVI-D) value at 17223-17335. Level 15 is level 14 plus the one write of the vendor's common config block our payload table has never carried, page 2 reg 0x08 = 03, which m1p-140514 showed is innocent. Level 16 is level 15 plus the re-lock pulse the vendor only issues at its first accepted mode, page 2 reg 0x07 |0x10 then &0xef (pseudo 19553-19558, notes/750 item 3). Levels 17 and 18 are the last two page-1 cells the vendor's common block writes and our table never carried: 17 writes page 1 regs 0x17/0x18/0x19 = 02 (the value the pseudo takes when dev+0x6164 == 0, pseudo 17092-17099), and 18 adds page 1 reg 0x27 = 00. Both proved innocent: levels 14 through 18 give byte-identical digital readings, and 0x27 reads back 1e after we write 00, which shows it is a chip-driven status cell rather than configuration (notes/751). Levels 10 and 11 split the tail itself: 10 writes the tail's slave 0x9c writes with no FPGA GPIO pair, 11 the GPIO pair with no slave 0x9c writes. Levels 7, 8 and 9 split what is left after page 2 was ruled out: 7 writes the page 1 group only, 8 the page 0 group only, and 9 the subsys-0x17 tail only (page 0 0xb7/0xb8/0x51 and page 2 reg 0x07), with no payload. Levels 5 and 6 go one step further and leave the ADC alone altogether: 5 writes only the FPGA route (no MST reset pulse, no slave 0x9c write of any kind), and 6 writes the route plus the reset pulse but no slave 0x9c configuration - which is the test of whether the pulse simply wipes the inherited configuration the ADC was measuring with. Geometry is NOT changed: this pass asks whether pixels reach the front end at all, and the mode read printed afterwards says what the source is. Reloading the module re-applies the certified analog route, so a pass does not have to be undone by hand. Levels for bisecting, added after m1p-153838 took the ADC from a locked measurement to free-running counters: 2 = payload without FUN_000163f0 or the auto phase; 3 = payload plus FUN_000163f0, no auto phase; 4 = the page 0 and page 1 payload only (page 2 skipped), no FUN_000163f0 and no auto phase. The telltale for every level is the detector print that follows: locked counters run in the low thousands, free-running ones collapse toward 0 and 1.");

static void gpio_rmw(const char *why, u32 andv, u32 orv)
{
	u32 now = rd(0xe004);
	u32 next;

	if (now == 0xffffffffu) {
		pci_warn(pdev_own, "gpio rmw (%s): 0xe004 did not answer, so nothing was written\n", why);
		return;
	}
	next = (now & andv) | orv;
	tw(0xe004, next);
	gpio_wr_shadow = next;
	pci_info(pdev_own, "gpio rmw (%s): 0xe004 %08x -> %08x (read, then and %08x or %08x; the read is the point - a literal would have clobbered whatever else lives in this cell)\n",
		 why, now, next, andv, orv);
}

static void mst9c_rmw(u16 reg, u8 andv, u8 orv)
{
	u8 v;

	if (!mst9c_read(reg, &v)) {
		pci_warn(pdev_own, "mst dvi: read-modify-write of page %02x reg %02x aborted, the read failed\n",
			 reg >> 8, reg & 0xff);
		return;
	}
	mst9c_write(reg, (u8)((v & andv) | orv));
}

static u32 mst9c_auto_phase(void)
{
	static const u8 cnt[] = { 0x00e9, 0x00e8, 0x00e7, 0x00e6 };
	u8 keep1e = 0, keep1f = 0;
	u32 best = 0;
	int best_phase = 0;
	int phase;

	if (!mst9c_read(0x001e, &keep1e))
		keep1e = 0;
	if (!mst9c_read(0x001f, &keep1f))
		keep1f = 0;
	mst9c_write(0x001e, 0);
	mst9c_write(0x001f, 0);
	mst9c_write(0x00e0, 0);
	for (phase = 0; phase < 0x41; phase += 4) {
		u32 v = 0;
		int q;
		u8 b;

		mst9c_write(0x0004, (u8)(phase << 2));
		mst9c_write(0x00e0, 0x80);
		msleep(50);
		mst9c_write(0x00e0, 0x40);
		for (q = 0; q < 4; q++) {
			b = 0;
			if (!mst9c_read(cnt[q], &b))
				b = 0;
			if (q == 0)
				b &= 3;
			v = (v << 8) | b;
		}
		if (phase && v > best) {
			best = v;
			best_phase = phase;
		}
	}
	mst9c_write(0x00e0, 0);
	mst9c_write(0x001e, keep1e);
	mst9c_write(0x001f, keep1f);
	mst9c_write(0x0004, (u8)(best_phase << 2));
	pci_info(pdev_own, "mst dvi: auto phase settled on 0x%02x with count %u (the vendor leaves this in page 0 register 4; a count of 0 at every phase means the ADC still sees nothing)\n",
		 best_phase, best);
	return best;
}

static int route_retry = 5;
module_param(route_retry, int, 0444);
MODULE_PARM_DESC(route_retry, "Attempts at the digital route select (slave 0x98 reg 0x20 = 0) before the digital bring-up gives up, with an i2c_recover() and 20 ms between attempts. Default 5. notes/812 found this write failing in every pass of the campaign while a later re-assert reported success, which made every 'digital' pass a description of an analog-routed card.");

static int route_force;
module_param(route_force, int, 0444);
MODULE_PARM_DESC(route_force, "1 = continue the digital bring-up even if the route select never completes. Default 0 = stop, because the payload, ADC configuration and output stage would then all be applied behind an FPGA that was never switched (notes/812). Kept so a pass can deliberately compare the two orders.");

static void mst9c_dvi_bringup(int level)
{
	static const struct { u8 page, reg, op, val; } payload[] = {
#define MST_W(p, r, v)	{ p, r, 0, v }
#define MST_OR(p, r, v)	{ p, r, 1, v }
#define MST_AN(p, r, v)	{ p, r, 2, v }
		MST_OR(0, 0xb7, 0x02), MST_W(0, 0x41, 0x6f), MST_W(0, 0xb8, 0x00),
		MST_W(1, 0x0f, 0x02), MST_W(1, 0x16, 0x30), MST_W(1, 0x1a, 0x50),
		MST_OR(1, 0x2a, 0x07), MST_W(1, 0x24, 0x40), MST_W(1, 0x25, 0x00),
		MST_W(1, 0x30, 0x80), MST_W(1, 0x31, 0x00), MST_W(1, 0x32, 0x00),
		MST_W(0, 0xb0, 0x14), MST_OR(0, 0xae, 0x04), MST_W(0, 0xad, 0x05),
		MST_W(0, 0xb1, 0xc0), MST_W(0, 0xb2, 0x00), MST_W(0, 0xb3, 0x00),
		MST_W(0, 0xb4, 0x55), MST_AN(0, 0xb4, 0xfc),
		MST_W(2, 0x01, 0x61), MST_W(2, 0x02, 0xf5), MST_OR(2, 0x03, 0x02),
		MST_W(2, 0x04, 0x01), MST_W(2, 0x05, 0x00), MST_W(2, 0x06, 0x08),
		MST_W(2, 0x1c, 0x1a), MST_W(2, 0x1d, 0x00), MST_W(2, 0x1e, 0x00),
		MST_W(2, 0x1f, 0x00), MST_OR(2, 0x25, 0xa2), MST_OR(2, 0x02, 0x80),
		MST_OR(2, 0x07, 0x04), MST_W(2, 0x17, 0xc0), MST_W(2, 0x19, 0xff),
		MST_W(2, 0x1a, 0xff), MST_W(2, 0x1b, 0xfc), MST_W(2, 0x20, 0x00),
		MST_AN(2, 0x21, 0xfc), MST_W(2, 0x22, 0x26), MST_W(2, 0x27, 0x00),
		MST_OR(2, 0x2e, 0xa1),
#undef MST_W
#undef MST_OR
#undef MST_AN
	};
	size_t q;
	int failed = 0, skipped = 0;

	bool do_163f0 = (level == 1 || level == 3 || level == 12 || level == 14 || level == 15 || level == 16 || level == 17 || level == 18 || level == 19 || level == 20);
	bool do_phase = (level == 1 || level == 12 || level == 14 || level == 15 || level == 16 || level == 17 || level == 18 || level == 19 || level == 20);
	bool do_pulse = (level != 5);
	bool do_tail_i2c = (level != 11);
	bool do_tail_gpio = (level != 10 && level != 13);

	bool do_51 = (level != 12 && level != 13 && level != 14 && level != 15 && level != 16 && level != 17 && level != 18 && level != 19);
	bool do_51_88 = (level == 19);
	bool do_51_21 = (level == 14 || level == 15 || level == 16 || level == 17 || level == 18);

	bool do_p2_08 = (level == 15 || level == 16 || level == 17 || level == 18);

	bool do_relock = (level == 16 || level == 17 || level == 18);

	bool do_p1_1719 = (level == 17 || level == 18);

	bool do_p1_27 = (level == 18);

	bool do_p0 = (level >= 1 && level <= 4) || level == 8 || level == 12 || level == 14 || level == 15 || level == 16 || level == 17 || level == 19 || level == 20;
	bool do_p1 = (level >= 1 && level <= 4) || level == 7 || level == 12 || level == 14 || level == 15 || level == 16 || level == 17 || level == 19 || level == 20;
	bool do_p2 = (level == 1 || level == 2 || level == 12 || level == 14 || level == 15 || level == 16 || level == 17 || level == 18 || level == 19 || level == 20);
	u8 v;

	if (!level)
		return;
	pci_info(pdev_own, "mst dvi: switching the FPGA from the analog route to the digital one and configuring the MST3367 - the analog capture this module just certified stops working for this load until the module is reloaded (fetable writes 0x98 reg 0x20 = 1 again)\n");

	{
		int tries, ok_route = 0;
		u8 back20 = 0xee;

		for (tries = 1; tries <= route_retry; tries++) {
			i2c_recover();
			if (fe_write(0x98, 0x20, 0x00)) {
				ok_route = tries;
				break;
			}
			msleep(20);
		}
		(void)fe_read(0x98, 0x20, &back20);
		if (ok_route) {
			pci_info(pdev_own, "mst dvi: the digital route select (0x98 reg 0x20 = 0) completed on attempt %d of %d; it reads back %02x (0xee = unread, which on this slave is the norm - it has never read successfully in this campaign, notes/812)\n",
				 ok_route, route_retry, back20);
		} else {
			pci_warn(pdev_own, "mst dvi: the digital route select (0x98 reg 0x20 = 0) FAILED on all %d attempts, engine error word 0xcfe0 = %08x. The FPGA is still listening to the analog path, so the payload, the ADC configuration and the output stage below would all be applied to a card that was never switched - stopping here unless route_force=1, because a pass that runs them anyway measures nothing about the digital path (notes/812)\n",
				 route_retry, rd(0xcfe0));
			if (!route_force)
				return;
		}
	}

	if (do_pulse) {
		gpio_rmw("MST pulse 1 of 3", ~0x10000u, 0x20000u);
		msleep(50);
		gpio_rmw("MST pulse 2 of 3", 0xffffffffu, 0x30000u);
		msleep(50);
		gpio_rmw("MST pulse 3 of 3", ~0x10000u, 0x20000u);
		msleep(50);
	} else {
		pci_info(pdev_own, "mst dvi: the MST reset pulse SKIPPED at level %d, so the ADC keeps whatever configuration it booted or inherited\n", level);
	}

	for (q = 0; q < ARRAY_SIZE(payload); q++) {
		u16 reg = (u16)((payload[q].page << 8) | payload[q].reg);

		if ((payload[q].page == 0 && !do_p0) || (payload[q].page == 1 && !do_p1) ||
		    (payload[q].page == 2 && (!do_p2 || level == 4))) {
			skipped++;
			continue;
		}
		switch (payload[q].op) {
		case 0:
			if (!mst9c_write(reg, payload[q].val))
				failed++;
			break;
		case 1:
			mst9c_rmw(reg, 0xff, payload[q].val);
			break;
		default:
			mst9c_rmw(reg, payload[q].val, 0);
			break;
		}
	}
	pci_info(pdev_own, "mst dvi: FUN_00030ba0 payload applied - %zu operation(s) on slave 0x9c pages 0, 1 and 2, %d write(s) incomplete, %d skipped at level %d\n",
		 ARRAY_SIZE(payload), failed, skipped, level);

	if (level == 5 || level == 6 || level == 7 || level == 8)
		goto dvi_route_only;

	if (do_tail_i2c) {
		mst9c_rmw(0x00b7, 0xfd, 0);
		mst9c_write(0x00b8, 0x10);
		mst9c_write(0x00b8, 0x00);
		mst9c_write(0x0207, 0xf4);
		mst9c_write(0x0207, 0x04);
		if (do_51) {
			mst9c_write(0x0051, 0x81);
		} else if (do_51_88) {
			mst9c_write(0x0051, 0x88);
			pci_info(pdev_own, "mst dvi: page 0 reg 0x51 written as 88 - the community MST3367 driver's `dvi mode?` branch (hdcapm mst3367-drv.c), which uses 89 for HDMI. Our vendor export never writes 88 anywhere; it writes 81/89 for inputs 0/1. Level 19 (notes/804)\n");
		} else if (do_51_21) {
			mst9c_write(0x0051, 0x21);
			pci_info(pdev_own, "mst dvi: page 0 reg 0x51 written as 21, the vendor's INPUT-2 value for subsystem byte 0x17 at pseudo 17401-17409 - input 2 is COMPONENT in notes/21's numbering (notes/795). The 81 written at the other levels is the input-0/1 (HDMI/DVI-D) value from the branch at 17223-17335, which is why it killed the feed - the write was never the problem, the value was (notes/750)\n");
		} else {
			u8 b51 = 0xee;

			mst9c_read(0x0051, &b51);
			pci_info(pdev_own, "mst dvi: page 0 reg 0x51 NOT written at level %d; it reads %02x (note 205's dump of this card had 01, the vendor's subsys-0x17 branch writes 81)\n",
				 level, b51);
		}
		mst9c_rmw(0x00b7, 0xfd, 0);
		if (do_p2_08) {
			mst9c_write(0x0208, 0x03);
			pci_info(pdev_own, "mst dvi: page 2 reg 0x08 written as 03 at level = 15, the one write of the vendor's common config block our payload table never had (notes/750)\n");
		}
		if (do_relock) {
			mst9c_rmw(0x0207, 0xff, 0x10);
			mst9c_rmw(0x0207, 0xef, 0);
			if (do_p1_1719) {
				mst9c_write(0x0117, 0x02);
				mst9c_write(0x0118, 0x02);
				mst9c_write(0x0119, 0x02);
				if (do_p1_27) {
					mst9c_write(0x0127, 0x00);
					pci_info(pdev_own, "mst dvi: page 1 reg 0x27 written as 00, where the dump of every level so far reads a6 - the one cell the extended dump proved we leave in a different state than the vendor does\n");
				}
				pci_info(pdev_own, "mst dvi: page 1 regs 0x17/0x18/0x19 written as 02, the dev+0x6164 == 0 branch of pseudo 17098-17104. The chip holds 00 at those three today, so this is the only value the vendor ever writes there that we are not already seeing\n");
			}
			pci_info(pdev_own, "mst dvi: page 2 reg 0x07 pulsed |10 then &ef, the re-lock pulse the vendor issues at its FIRST accepted mode (pseudo 19553-19558) and we have never made. Applied at bring-up because no mode lock is being accepted (notes/750 item 3)\n");
		}
	} else {
		pci_info(pdev_own, "mst dvi: the tail's slave 0x9c writes SKIPPED at level %d\n", level);
	}
	if (do_tail_gpio) {
		gpio_rmw("subsys 0x17 pair 1 of 2", ~0x100000u, 0x4000000u);
		gpio_rmw("subsys 0x17 pair 2 of 2", ~0x20u, 0);
	} else {
		pci_info(pdev_own, "mst dvi: the tail's FPGA GPIO pair SKIPPED at level %d\n", level);
	}

	if (level == 20) {
		static const u8 csctbl[] = {
			0x40,
			0x08, 0x02, 0x03, 0x65, 0x7E, 0x28,
			0x78, 0xB9, 0x0B, 0x65, 0x79, 0xD6,
			0x7F, 0x45, 0x01, 0x27, 0x08, 0x02,
			0x20, 0x00, 0x02, 0x81, 0x20, 0x01,
			0x15, 0x95, 0x05, 0x20, 0xC0, 0x08,
		};
		size_t ci;
		int cfailed = 0;

		if (!mst9c_write(0x00b0, 0x20))
			cfailed++;
		if (!mst9c_write(0x00ab, 0x15))
			cfailed++;
		mst9c_rmw(0x00ac, 0xc0, 0x15);
		if (!mst9c_write(0x0090, 0x15))
			cfailed++;
		if (!mst9c_write(0x0091, 0x15))
			cfailed++;
		for (ci = 0; ci < ARRAY_SIZE(csctbl); ci++)
			if (!mst9c_write((u16)(0x92 + ci), csctbl[ci]))
				cfailed++;
		if (!mst9c_write(0x00e2, 0x00))
			cfailed++;
		pci_info(pdev_own, "m1 output: level 20 wrote the MST3367 output stage the vendor payload never touches - page 0 0xB0 = 0x20 (hdcapm: YUV422 / 8-bit / EXTERNAL SYNC, overwriting the certified 0x14), 0xAB/0xAC/0x90/0x91 colour range, the %zu-byte CSC matrix at 0x92, 0xE2 = 0 (disable auto position); %d transfer(s) did not complete (notes/804 s3)\n",
			 ARRAY_SIZE(csctbl), cfailed);
	}

	if (do_163f0) {
		mst9c_write(0x0000, 0x80);
		mst9c_write(0x0024, 0xc0);
		mst9c_write(0x0000, 0x00);
		mst9c_rmw(0x0021, 0xf9, 0x01);
		if (mst9c_read(0x0010, &v))
			mst9c_write(0x0010, (u8)((v & 0x0f) | 0xd0));
		mst9c_write(0x0011, 0x2d);
		mst9c_write(0x0020, 0xc0);
		mst9c_write(0x0021, 0x04);
		mst9c_rmw(0x000e, 0xef, 0x30);
		pci_info(pdev_own, "mst dvi: FUN_000163f0 applied (page 0 0x00 pulse, 0x24 = c0, 0x21, 0x10 drive strength, 0x11 = 2d, 0x20 = c0, 0xe with bit 5 set)\n");
	} else {
		pci_info(pdev_own, "mst dvi: FUN_000163f0 SKIPPED at level %d\n", level);
	}

	if (do_phase)
		mst9c_auto_phase();
	else
		pci_info(pdev_own, "mst dvi: auto phase SKIPPED at level %d\n", level);

dvi_route_only:

	if (!fe_write(0x98, 0x24, 0x01))
		pci_warn(pdev_own, "mst dvi: the path enable (0x98 reg 0x24 = 1) did not complete\n");
	if (!fe_write(0x98, 0x25, 0x01))
		pci_warn(pdev_own, "mst dvi: the route register (0x98 reg 0x25 = 1) did not complete\n");
	msleep(10);
	pci_info(pdev_own, "mst dvi: done. What this pass can prove, in order: (1) the detector read below, whether the ADC now measures a mode - it already measured without any of this, so look for the values CHANGING or a sync class appearing, not merely a decode; (2) whether any payload reaches the ring at all. Geometry is untouched, so a source that is not the certified 262-line 60 Hz mode can deliver garbage and still prove the feed.\n");
}

struct adc_mode {
	u32 hcnt, vcnt, lcnt;
	u32 hp, vp, ht, vt, delay;
	int cls;
};

static void mst9c_mode_values(const u8 *r, struct adc_mode *m)
{
	m->hcnt = (u32)(r[2] & 0x3f) << 8 | r[3];
	m->vcnt = (u32)(r[4] & 0x3f) << 8 | r[5];
	m->lcnt = (u32)(r[6] & 0x07) << 8 | r[7];
	m->hp = m->hcnt ? 1600000 / m->hcnt : 0;
	m->vp = m->vcnt ? 1250000 / m->vcnt : 0;
	m->ht = m->hp ? (1650000 / m->hp) & 0xfffffff8u : 0;
	m->vt = m->hcnt ? (m->vcnt * 0x500 + (m->hcnt >> 1)) / m->hcnt : 0;
	m->delay = (m->vcnt * 2 + 0x7e) / 0x7d;
	m->cls = 0;
	if (r[0] & 0x80)
		m->cls = (r[0] & 0x10) ? 1 : 2;
	else if (!(r[0] & 0x10) && (r[1] & 0x40))
		m->cls = 3;
}

static void mst9c_mode_decode(const u8 *r, bool readable)
{
	struct adc_mode m;

	if (!readable) {
		pci_info(pdev_own, "mst adc mode: some detector register could not be read, so no decode and no verdict - the raw line above is the whole measurement this pass\n");
		return;
	}
	mst9c_mode_values(r, &m);
	if (!m.cls) {
		pci_info(pdev_own, "mst adc mode: with 0x14 = %02x and 0x15 = %02x the vendor's detector returns no measurement at all - that is its no-digital-signal case, and composite leaves these registers idle\n",
			 r[0], r[1]);
		return;
	}

	if (m.hcnt < 256 || m.vcnt < 256) {
		pci_info(pdev_own, "mst adc mode: the counters are NOT locked - hcnt %u and vcnt %u are far below the thousands a locked chip gives, so there is no line rate, no line count and no refresh to report. The raw bytes are the finding here, not a mode.\n",
			 m.hcnt, m.vcnt);
		return;
	}

	pci_info(pdev_own, "MST3367_ADC_MODE_DETECT( ht:%u vt:%u hp:%u vp:%u delay:%u ) sync class %d\n",
		 m.ht, m.vt, m.hp, m.vp, m.delay, m.cls);
	pci_info(pdev_own, "mst adc mode: line rate %u Hz (hp %u by 100), total lines %u, second line count %u, refresh %u Hz (vp %u over 10); hcnt %u vcnt %u%s\n",
		 m.hp * 100, m.hp, m.vt, m.lcnt, m.vp / 10, m.vp, m.hcnt, m.vcnt,
		 m.lcnt && m.vt != m.lcnt ? " (the two line counts DISAGREE)" : "");
	if (m.hp >= 152 && m.hp <= 162 && m.vt >= 256 && m.vt <= 268)
		pci_info(pdev_own, "mst adc mode: that is the mode we already program - about 15.7 kHz, 262 lines, 60 Hz, the 720 x 240 @ 60 set - so this input needs no new geometry words, only a front end that feeds them\n");
	else
		pci_info(pdev_own, "mst adc mode: that is not the certified 262-line mode, so the geometry cells and the field declaration have to change with it (notes/721, notes/733)\n");
}

static void mst9c_adc_detect(void)
{
	static const u16 regs[] = { 0x0014, 0x0015, 0x0057, 0x0058, 0x0059, 0x005a,
				    0x005b, 0x005c, 0x005d, 0x005e, 0x005f };
	u8 first[ARRAY_SIZE(regs)], now[ARRAY_SIZE(regs)];
	bool ok[ARRAY_SIZE(regs)];
	size_t i;
	int sample, flags_stable = 1, meas_stable = 1;
	bool all_ok = true;

	if (!mst_adc)
		return;
	for (sample = 0; sample < 3; sample++) {
		if (sample)
			msleep(100);
		for (i = 0; i < ARRAY_SIZE(regs); i++) {
			ok[i] = mst9c_read(regs[i], &now[i]);
			if (!ok[i])
				now[i] = 0xee;
		}
		if (sample == 0) {
			memcpy(first, now, sizeof(first));
			for (i = 0; i < ARRAY_SIZE(regs); i++)
				if (!ok[i])
					all_ok = false;
			pci_info(pdev_own, "mst adc detect: page 0 14..15 = %02x %02x, 57..5f = %02x %02x %02x %02x %02x %02x %02x %02x %02x, flags 0x14 bit 0x10 = %d, 0x15 bit 0x40 = %d%s\n",
				 now[0], now[1], now[2], now[3], now[4], now[5], now[6], now[7], now[8], now[9], now[10],
				 (now[0] & 0x10) ? 1 : 0, (now[1] & 0x40) ? 1 : 0,
				 all_ok ? "" : "  (ee IS A FAILURE MARKER, NOT A REGISTER VALUE: some reads did not complete)");
			continue;
		}
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			if (now[i] != first[i]) {

				if (i <= 1)
					flags_stable = 0;
				else
					meas_stable = 0;
			}

		{
			char diff[3 * ARRAY_SIZE(regs) + 1];
			int n = 0;

			for (i = 0; i < ARRAY_SIZE(regs); i++)
				if (now[i] != first[i])
					n += scnprintf(diff + n, sizeof(diff) - n, "%s%02x",
						       n ? " " : "", regs[i] & 0xff);
			pci_info(pdev_own, "mst adc detect: sample %d: 14..15 = %02x %02x, 59..5a = %02x %02x, flags = %d %d%s%s\n",
				 sample, now[0], now[1], now[4], now[5],
				 (now[0] & 0x10) ? 1 : 0, (now[1] & 0x40) ? 1 : 0,
				 n ? " - moved: page 0 " : "", n ? diff : "");
		}
		if (all_ok) {
			struct adc_mode a, b;
			bool this_ok = true;

			for (i = 0; i < ARRAY_SIZE(regs); i++)
				if (!ok[i])
					this_ok = false;
			if (this_ok) {
				mst9c_mode_values(first, &a);
				mst9c_mode_values(now, &b);
				if (a.hp != b.hp || a.vt != b.vt || a.vp != b.vp)
					pci_info(pdev_own, "mst adc mode: sample %d decodes to %u Hz line rate, %u total lines, %u Hz refresh; the first sample decoded to %u Hz, %u lines, %u Hz\n",
						 sample, b.hp * 100, b.vt, b.vp / 10,
						 a.hp * 100, a.vt, a.vp / 10);
			}
		}
	}
	pci_info(pdev_own, "mst adc detect: verdict - flag cells 0x14/0x15 %s, measurement cells 0x57-0x5f %s across 3 samples about 100 ms apart. An input-status report needs the first; a mode read needs the second, and the decode above says whether any wobble changed the mode at all.\n",
		 flags_stable ? "were identical" : "were NOT identical",
		 meas_stable ? "were identical" : "were not identical, see the moved lists");
	mst9c_mode_decode(first, all_ok);
}

static int digital_dump;
module_param(digital_dump, int, 0444);
MODULE_PARM_DESC(digital_dump, "1 = read-only dump of the TMDS/HDMI side of slave 0x9c: page 0 0x51 (the input-tagged cell), 0x55 (the vendor's R0055), the arm cells 0xe2/0xe3/0xe4, and the measurement pairs 0xf3..0xfa, plus page 2 reg 0x9b; sampled twice about 300 ms apart and combined with the vendor's own arithmetic (pseudo 19455-19471). No writes at all, and it does not arm the measurement - a cell that reads zero may simply have never been armed, which is the question this answers and the arm pass would not. Run it with the card on HDMI and a live digital source: notes/749 predicts the ADC detector goes blind there (no sync class), so the ADC line and this line together separate 'the ADC is blind, as expected' from 'the digital block is silent'. Note that this runs AFTER fe_bringup and after mst9c_block's audio recipe, so it is a post-recipe view: for a bind-time reading before any 0x9c write in the load, use state_carry=1 (notes/754). Default 0.");

static void mst9c_digital_dump(void)
{
	static const u16 meas[] = { 0x00f3, 0x00f4, 0x00f5, 0x00f6,
				    0x00f7, 0x00f8, 0x00f9, 0x00fa };
	u8 a[ARRAY_SIZE(meas)], b[ARRAY_SIZE(meas)];
	bool ok_a = true, ok_b = true;
	size_t i;
	int pair;

	if (!digital_dump)
		return;
	for (i = 0; i < ARRAY_SIZE(meas); i++) {
		if (!mst9c_read(meas[i], &a[i])) {
			a[i] = 0xee;
			ok_a = false;
		}
	}
	msleep(300);
	for (i = 0; i < ARRAY_SIZE(meas); i++)
		if (!mst9c_read(meas[i], &b[i]))
			b[i] = 0xee;
		else if (a[i] != b[i])
			ok_b = false;
	pci_info(pdev_own, "digital dump: page 0 f3..fa = %02x %02x %02x %02x %02x %02x %02x %02x%s\n",
		 a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7],
		 ok_a ? "" : "  (ee IS A FAILURE MARKER, NOT A REGISTER VALUE: some reads did not complete)");
	pci_info(pdev_own, "digital dump: second sample %02x %02x %02x %02x %02x %02x %02x %02x - %s\n",
		 b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
		 ok_b ? "identical, so these cells are not counting" : "AT LEAST ONE CELL MOVED, so a TMDS counter is running");
	if (!ok_a) {
		pci_info(pdev_own, "digital dump: no decode, the reads themselves failed\n");
		return;
	}

	{
		u32 f0 = (u32)a[0] | (u32)(a[1] & 0xf) << 8;
		u32 f1 = (u32)a[2] | (u32)(a[3] & 0xf) << 8;
		u32 f2 = (u32)a[4] | (u32)(a[5] & 0xf) << 8;
		u32 f3 = (u32)a[6] | (u32)(a[7] & 0xf) << 8;
		s32 wide = (s32)f1 - (s32)f0 + 1;
		s32 tall = (s32)f3 - (s32)f2 + 1;

		pci_info(pdev_own, "digital dump: the four combined values are %u %u %u %u; the vendor forms (f5|f6) - (f3|f4) + 1 = %d and (f9|fa) - (f7|f8) + 1 = %d and only accepts the mode when both exceed 1 and the second is a multiple of 8 and the product stays under its two guards (pseudo 19484-19495). notes/749 decoded the printed quintuple as (htotal samples, active, vtotal, line rate in 100 Hz, refresh in 0.1 Hz), and htotal = active x 1.5 at two points - that pairing is still an INFERENCE, so these two numbers are raw until a third mode confirms it\n",
			 f0, f1, f2, f3, wide, tall);
		if (wide <= 1 || tall <= 1)
			pci_info(pdev_own, "digital dump: the vendor would reject this - it reaches its no-match path and WRITES 0xe2 = 80, 0xe3 = 8, 0xe4 = 0 before re-reading (pseudo 19445-19452). We write nothing, so if the arm cells below read as if never armed, that is the reason and not a dead block\n");
	}
	for (pair = 0; pair < 5; pair++) {
		static const u16 cell[5] = { 0x0051, 0x0055, 0x00e2, 0x00e3, 0x00e4 };
		u8 v;

		if (mst9c_read(cell[pair], &v))
			pci_info(pdev_own, "digital dump: page 0 reg %02x = %02x%s\n",
				 cell[pair], v,
				 cell[pair] == 0x51 ? "  (input-tagged: the vendor writes 0x81/0x89 on inputs 0/1, 0x21 or 1 on input 2 = DVI-D/HDMI, and 1 on input 3 = VGA - pseudo 17238-17412. There is no single vendor value for this cell)"
				     : cell[pair] == 0x55 ? "  (the vendor's R0055: 7f at 720p and 1080p, 7c at 640x480 per notes/749)" : "");
		else
			pci_info(pdev_own, "digital dump: page 0 reg %02x did not answer\n", cell[pair]);
	}
	{

		static const u16 cell1[6] = { 0x0117, 0x0118, 0x0119, 0x0124, 0x0126, 0x0127 };
		static const u16 cell2[7] = { 0x0201, 0x0202, 0x0207, 0x0208, 0x0221, 0x0225, 0x022e };
		size_t k;
		u8 v;

		for (k = 0; k < ARRAY_SIZE(cell1); k++)
			if (mst9c_read(cell1[k], &v))
				pci_info(pdev_own, "digital dump: page 1 reg %02x = %02x%s\n", cell1[k], v,
					 k < 3 ? "  (the bring-up writes this at pseudo 17117-17121 but Ghidra lost the value; this is the value the chip actually holds)" : "");
			else
				pci_info(pdev_own, "digital dump: page 1 reg %02x did not answer\n", cell1[k]);
		for (k = 0; k < ARRAY_SIZE(cell2); k++)
			if (mst9c_read(cell2[k], &v))
				pci_info(pdev_own, "digital dump: page 2 reg %02x = %02x%s\n", cell2[k], v,
					 k >= 4 ? "  (the chip's input state machine; note 205's dump of this card had these at 00 where the vendor programs 61/f5/fc/a2/a1)" : "");
			else
				pci_info(pdev_own, "digital dump: page 2 reg %02x did not answer\n", cell2[k]);
	}
	{
		u8 v9b;

		if (mst9c_read(0x029b, &v9b))
			pci_info(pdev_own, "digital dump: page 2 reg 9b = %02x (read by the poll near TMDS_GET_TYPE, pseudo 19582)\n", v9b);
		else
			pci_info(pdev_own, "digital dump: page 2 reg 9b did not answer\n");
	}
	pci_info(pdev_own, "digital dump: what this pass can answer. If the ADC line above reports NO sync class and these cells are still, the chip is doing exactly what notes/749 saw and both readings are consistent - the ADC is blind to TMDS and the digital block needs its own arm before it measures. If the ADC line still MEASURES a mode, this card is not actually on the TMDS front end and the digital branch never runs.\n");
}

static int state_carry;
module_param(state_carry, int, 0444);
MODULE_PARM_DESC(state_carry, "1 = notes/753 state-carry probe, read-only and earlier than every other 0x9c visit in this load: dumps the digital cell set at bind, before fe_bringup's audio recipe writes page 0 0x54/0x0e, twice about 1 s apart. Prints the two cells the vendor's own DebugView reads for us (page 0 0x55 and the measurement pairs 0xf3..0xfa) plus the carrier cells nobody on our side ever writes (page 0 0x51, 0xe2/0xe3/0xe4; page 1 0x17/0x18/0x19/0x24/0x26; page 2 0x01/0x02/0x07/0x08/0x21/0x25/0x2e/0x9b), one compact fingerprint line per sample for pass-to-pass diffing. 0 (default) = not run. Run it after booting Windows WITHOUT AmaRec (pass B) and again after booting Windows WITH a live DVI preview (pass C); notes/753 section 5 gives the verdict rules.");

static void mst9c_state_carry(void)
{
	static const u16 carrier[] = {
		0x0051, 0x00e2, 0x00e3, 0x00e4,
		0x0117, 0x0118, 0x0119, 0x0124, 0x0126,
		0x0201, 0x0202, 0x0207, 0x0208, 0x0221, 0x0225, 0x022e, 0x029b,
	};
	static const u16 meas[] = {
		0x00f3, 0x00f4, 0x00f5, 0x00f6, 0x00f7, 0x00f8, 0x00f9, 0x00fa,
	};
	static const u16 ctrl[] = { 0x0054, 0x000e, 0x0055, 0x0014, 0x0015 };
	u8 c[2][ARRAY_SIZE(carrier)], m[2][ARRAY_SIZE(meas)], k[2][ARRAY_SIZE(ctrl)];
	int sample, i;
	bool changed = false;

	if (!state_carry)
		return;
	pci_info(pdev_own, "state carry: notes/753 reading slave 0x9c BEFORE anything in this load writes it - the only 0x9c writes this module makes without mst_dvi/digital_arm/adc pulse+phase are page 0 0x54 and 0x0e, both in mst9c_block(), which has not run yet\n");
	for (sample = 0; sample < 2; sample++) {
		for (i = 0; i < (int)ARRAY_SIZE(carrier); i++)
			c[sample][i] = mst9c_read(carrier[i], &c[sample][i]) ? c[sample][i] : 0xee;
		for (i = 0; i < (int)ARRAY_SIZE(meas); i++)
			m[sample][i] = mst9c_read(meas[i], &m[sample][i]) ? m[sample][i] : 0xee;
		for (i = 0; i < (int)ARRAY_SIZE(ctrl); i++)
			k[sample][i] = mst9c_read(ctrl[i], &k[sample][i]) ? k[sample][i] : 0xee;

		pci_info(pdev_own, "state carry: sample %d control 54=%02x 0e=%02x 55=%02x adc14=%02x adc15=%02x | f3..fa=%02x %02x %02x %02x %02x %02x %02x %02x | carrier p0:51=%02x e2=%02x e3=%02x e4=%02x p1:17=%02x 18=%02x 19=%02x 24=%02x 26=%02x p2:01=%02x 02=%02x 07=%02x 08=%02x 21=%02x 25=%02x 2e=%02x 9b=%02x%s\n",
			 sample, k[sample][0], k[sample][1], k[sample][2],
			 k[sample][3], k[sample][4],
			 m[sample][0], m[sample][1], m[sample][2], m[sample][3],
			 m[sample][4], m[sample][5], m[sample][6], m[sample][7],
			 c[sample][0], c[sample][1], c[sample][2], c[sample][3],
			 c[sample][4], c[sample][5], c[sample][6], c[sample][7], c[sample][8],
			 c[sample][9], c[sample][10], c[sample][11], c[sample][12],
			 c[sample][13], c[sample][14], c[sample][15], c[sample][16],
			 sample == 0 ? "" : "  (second sample, about 1 s later)");
		if (sample == 1) {
			for (i = 0; i < (int)ARRAY_SIZE(carrier); i++)
				if (c[0][i] != c[1][i]) {
					pci_info(pdev_own, "state carry: carrier cell page %02x reg %02x moved %02x -> %02x between samples, so it is live state rather than a stored configuration and cannot carry a verdict on its own\n",
						 carrier[i] >> 8, carrier[i] & 0xff, c[0][i], c[1][i]);
					changed = true;
				}
			for (i = 0; i < (int)ARRAY_SIZE(meas); i++)
				if (m[0][i] != m[1][i]) {
					pci_info(pdev_own, "state carry: measurement cell page 0 reg %02x moved %02x -> %02x, so a TMDS counter is running with no write from us\n",
						 meas[i], m[0][i], m[1][i]);
					changed = true;
				}
		} else {
			msleep(1000);
		}
	}
	pci_info(pdev_own, "state carry: verdict rules (notes/753 section 5). Wiped = this fingerprint equals the never-touched baseline of m1p-150946 (55=23, f3..fa all 00, 51=03, p2 01/07/08/25/2e=00, 02=65, 21=00, p1 17/18/19/24/26=00, 9b=00) AND pass B with no AmaRec showed the same: chip state does not survive a warm reboot. Carried = any carrier cell differs from that baseline while pass B matched it. B-already-armed = pass B alone moves: vendor boot init is the whole difference and AmaRec input selection is irrelevant. A moving cell between the two samples here, or an ee, makes the pass inconclusive.%s\n",
		 changed ? "  WARNING: at least one cell moved between samples in THIS pass, so read the per-cell lines above before applying any rule" : "");
}

static int poll_route;
module_param(poll_route, int, 0444);
MODULE_PARM_DESC(poll_route, "N = replay the vendor's poll-tail route toggle on BAR0+0xe004 N times (pseudo 19757-19767: and ~0x20000, then and ~0x20000 or 0x20000, as genuine read-modify-writes of the live cell), 20 ms apart, with no other digital write of any kind. Prints the notes/754 fingerprint before and after so the delta is one string compare. 0 (default) = not run. notes/755: this is the only untested row left in the notes/751 inventory, and the only digital hypothesis the five state-carry passes leave standing.");

static void mst9c_poll_route(void)
{
	static const u16 cells[] = { 0x0055, 0x0051, 0x0014, 0x0015,
				     0x00f3, 0x00f4, 0x00f5, 0x00f6,
				     0x00f7, 0x00f8, 0x00f9, 0x00fa };
	u8 before[ARRAY_SIZE(cells)], after[ARRAY_SIZE(cells)];
	size_t i;
	int cycle;
	bool moved = false;

	if (!poll_route)
		return;
	for (i = 0; i < ARRAY_SIZE(cells); i++)
		before[i] = mst9c_read(cells[i], &before[i]) ? before[i] : 0xee;
	pci_info(pdev_own, "poll route: before - 55=%02x 51=%02x adc14=%02x adc15=%02x f3..fa=%02x %02x %02x %02x %02x %02x %02x %02x\n",
		 before[0], before[1], before[2], before[3],
		 before[4], before[5], before[6], before[7],
		 before[8], before[9], before[10], before[11]);
	for (cycle = 0; cycle < poll_route; cycle++) {
		gpio_rmw("poll tail, clear bit 17 (pseudo 19759-19760)", ~0x20000u, 0u);
		gpio_rmw("poll tail, set bit 17 (pseudo 19761-19767)", ~0x20000u, 0x20000u);
		msleep(20);
	}
	for (i = 0; i < ARRAY_SIZE(cells); i++)
		after[i] = mst9c_read(cells[i], &after[i]) ? after[i] : 0xee;
	pci_info(pdev_own, "poll route: after %d toggle pair(s) - 55=%02x 51=%02x adc14=%02x adc15=%02x f3..fa=%02x %02x %02x %02x %02x %02x %02x %02x\n",
		 poll_route, after[0], after[1], after[2], after[3],
		 after[4], after[5], after[6], after[7],
		 after[8], after[9], after[10], after[11]);
	for (i = 0; i < ARRAY_SIZE(cells); i++)
		if (before[i] != after[i]) {
			pci_info(pdev_own, "poll route: page %02x reg %02x moved %02x -> %02x\n",
				 cells[i] >> 8, cells[i] & 0xff, before[i], after[i]);
			moved = true;
		}
	pci_info(pdev_own, "poll route: verdict - %s. Null here is the last clean negative for the FPGA-route side of the digital path and would justify parking it on a closed instrument rather than on exhausted guesses; a move means the front end only ever responds to servicing, so the digital question becomes a poll loop, not a write list. Note this pass touched 0xe004, which the analog path also uses, so check the composite counters in the same log before trusting the analog side of it.\n",
		 moved ? "AT LEAST ONE CELL MOVED" : "byte-identical before and after");
}

static int digital_arm;
module_param(digital_arm, int, 0444);
MODULE_PARM_DESC(digital_arm, "1 = write the vendor's TMDS measurement arm (page 0 0xe2 = 80, 0xe3 = 8, 0xe4 = 0, pseudo 19445-19452) and re-read the measurement pairs 0xf3..0xfa and the ADC flags 0x14/0x15 twice about 300 ms apart. Run WITH digital_dump=1 so the unarmed baseline is in the same log. Nothing else is touched, and geometry/VI are untouched, so a mode appearing here does not yet mean pixels - it means the digital block measures, which is the thing to know. Default 0.");

static void mst9c_digital_arm(void)
{
	static const u16 meas[] = { 0x00f3, 0x00f4, 0x00f5, 0x00f6,
				    0x00f7, 0x00f8, 0x00f9, 0x00fa };
	size_t i;
	int sample;

	if (!digital_arm)
		return;
	pci_info(pdev_own, "digital arm: writing the vendor's arm triple, page 0 e2 = 80, e3 = 08, e4 = 00 (pseudo 19445-19452)\n");
	mst9c_write(0x00e2, 0x80);
	mst9c_write(0x00e3, 0x08);
	mst9c_write(0x00e4, 0x00);

	for (sample = 0; sample < 3; sample++) {
		u8 v[ARRAY_SIZE(meas)], e2 = 0, e3 = 0, e4 = 0, f14 = 0, f15 = 0;
		bool ok = true;

		if (sample)
			msleep(300);
		for (i = 0; i < ARRAY_SIZE(meas); i++) {
			if (!mst9c_read(meas[i], &v[i])) {
				v[i] = 0xee;
				ok = false;
			}
		}
		if (!mst9c_read(0x00e2, &e2) || !mst9c_read(0x00e3, &e3) || !mst9c_read(0x00e4, &e4))
			ok = false;
		if (!mst9c_read(0x0014, &f14) || !mst9c_read(0x0015, &f15))
			ok = false;
		{
			u32 a0 = (u32)v[0] | (u32)(v[1] & 0xf) << 8;
			u32 a1 = (u32)v[2] | (u32)(v[3] & 0xf) << 8;
			u32 a2 = (u32)v[4] | (u32)(v[5] & 0xf) << 8;
			u32 a3 = (u32)v[6] | (u32)(v[7] & 0xf) << 8;

			pci_info(pdev_own, "digital arm: sample %d f3..fa = %02x %02x %02x %02x %02x %02x %02x %02x -> combined %u %u %u %u, (f5|f6)-(f3|f4)+1 = %d, (f9|fa)-(f7|f8)+1 = %d; arm cells e2/e3/e4 = %02x %02x %02x; adc 14/15 = %02x %02x%s\n",
				 sample, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7],
				 a0, a1, a2, a3,
				 (int)a1 - (int)a0 + 1, (int)a3 - (int)a2 + 1,
				 e2, e3, e4, f14, f15,
				 ok ? "" : "  (ee IS A FAILURE MARKER, NOT A REGISTER VALUE)");
			if (a0 || a1 || a2 || a3)
				pci_info(pdev_own, "digital arm: the TMDS counters are NOT all zero after the arm - the digital block measures on this source, which is the first time that has been true on Linux\n");
			else if (sample == 2)
				pci_info(pdev_own, "digital arm: after the arm triple the measurement cells are still all zero and the ADC flags still report no measurement, so arming alone is not enough and the digital branch needs the rest of the vendor's input-2 setup, not just the poll's re-arm\n");
		}
	}
}

static void mst9c_shape_cmp(void)
{
	static const u16 regs[] = { 0x214, 0x014, 0x054, 0x00e, 0x05b, 0x134 };
	size_t i;
	int agree = 0, differ = 0, failed = 0;

	if (!mst9c_cmp)
		return;
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		u8 a = 0, b = 0;
		bool oa, ob;

		oa = mst9c_read(regs[i], &a);
		ob = mst9c1_read(regs[i], &b);
		if (!oa || !ob) {
			failed++;
			pci_info(pdev_own, "mst9c shape: register page %02x offset %02x: split shape %s(%02x), single-transaction shape %s(%02x)\n",
				 regs[i] >> 8, regs[i] & 0xff, oa ? "ok" : "FAILED", a,
				 ob ? "ok" : "FAILED", b);
			continue;
		}
		if (a == b)
			agree++;
		else
			differ++;
		pci_info(pdev_own, "mst9c shape: register page %02x offset %02x -> split %02x, single %02x %s\n",
			 regs[i] >> 8, regs[i] & 0xff, a, b, a == b ? "(agree)" : "(THEY DIFFER)");
	}
	pci_info(pdev_own, "mst9c shape: %d register(s) agree, %d differ, %d could not be read both ways - %s\n",
		 agree, differ, failed,
		 differ ? "the recipe's 0x9c traffic needs redoing with the vendor's shape" :
		 (agree ? "this device tolerates both shapes, for these registers at least" : "nothing readable to compare"));
}

static void mst9c_block(void)
{
	static const struct { u16 reg; bool wr; u8 val; } ops[] = {
		{ 0x214, false, 0 }, { 0x014, false, 0 }, { 0x054, false, 0 },
		{ 0x00e, false, 0 }, { 0x05b, false, 0 }, { 0x05c, false, 0 },
		{ 0x134, false, 0 }, { 0x20b, false, 0 }, { 0x20c, false, 0 },
		{ 0x248, false, 0 }, { 0x114, false, 0 }, { 0x114, false, 0 },
		{ 0x054, false, 0 }, { 0x054, true, 0x20 }, { 0x00e, false, 0 },
		{ 0x00e, true, 0x48 }, { 0x00e, false, 0 }, { 0x00e, true, 0x4c },
		{ 0x00e, false, 0 }, { 0x00e, true, 0x48 },
	};
	size_t i;
	int rf = 0, wf = 0;

	pci_info(pdev_own, "mst9c: the certified recipe visits the digital receiver at slave 0x9c even on a composite capture - %zu paged ops, values verbatim from pass 164112\n", ARRAY_SIZE(ops));
	for (i = 0; i < ARRAY_SIZE(ops); i++) {
		u8 v = 0xee;

		if (ops[i].wr) {
			if (!mst9c_write(ops[i].reg, ops[i].val))
				wf++;
			else
				pci_info(pdev_own, "mst9c: write 0x9c page %02x reg %02x = %02x\n", ops[i].reg >> 8, ops[i].reg & 0xff, ops[i].val);
		} else if (!mst9c_read(ops[i].reg, &v)) {
			rf++;
		} else {
			pci_info(pdev_own, "mst9c: read 0x9c page %02x reg %02x -> %02x\n", ops[i].reg >> 8, ops[i].reg & 0xff, v);
		}
		msleep(10);
	}
	pci_info(pdev_own, "mst9c: done - %d read(s) failed, %d write(s) incomplete (the certifying pass read 014 -> 25, 054 -> 20, 00e -> 48: the chip answers with no digital source)\n", rf, wf);
}

static void vi_start_ladder(int gate_ok);

static void ladder_run(int gate_ok)
{

	ladder_dead = 0;
	in_ladder = true;
	vi_start_ladder(gate_ok);
	in_ladder = false;
}

static void vi_start_ladder(int gate_ok)
{
	u32 v;
	int t;

	bam0_setup();

	if (gate_ok) {
		pci_info(pdev_own, "vstart21: vendor analog branch - slave 0x98 reg 0x21 pulsed 1 then 0, and no GPIO FPGA reset\n");
		exp_gate(1);
		exp_gate(0);
	}
	tw(0x0fe8, 0x000003ff);
	tw(0x9004, 0x00000007);
	tw(0x9004, 0x00000047);
	msleep(10);
	tw(0x0fe4, 0x000003ff);
	if (!m1_geom[0].off)
		m1_mode_apply(m1_mode);
	m1_geom_issue(m1_geom, "the ladder");

	for (t = 0; t < 8; t++)
		tw(0x8004 + t * 4, (u32)t * 0x800u);
	cgu_pre();
	tw(0x0104, 0x00000000);

	tw(0x0fe8, 0x000003ff);
	tw(0x0000, 0x00010000);
	tw(0x0000, 0xd0020000);
	for (t = 0; t < 4; t++) {
		if (rd(0x8000) == 0)
			break;
		msleep(25);
	}

	tw(0x8000, 0x00000007);
	for (t = 1; t <= 8; t++)
		tw(0x8004 + t * 4, 0);
	tw(0x8024, 0x00000007);
	for (t = 1; t <= 8; t++)
		tw(0x8028 + t * 4, 0);
	for (t = 0; t < 25; t++) {
		if (rd(0x0000) != 0xffffffffu)
			break;
		msleep(25);
	}
	tw(0x13124, 0x00000001);
	tw(0x13014, 0x00000001);
	tw(0x1304c, 0x00000000);
	tw(0x131f4, 0x00000001);
	tw(0x0000, 0x00010000);
	tw(0x0fe4, 0x00000000);
	tw(0x0fe8, 0x000003ff);
	tw(0x0180, 0); tw(0x0184, 0);
	tw(0x0380, 0); tw(0x0390, 0); tw(0x0394, 0);
	tw(0x9004, 0x00000007); msleep(5);
	tw(0x9004, 0x00000047); msleep(5);
	tw(0x9008, 0x00000007); msleep(5);
	tw(0x9008, 0x00000047); msleep(5);
	tw(0x9004, 0x000000c7);
	tw(0x9008, 0x000000c7);
	tw(0x9004, 0x00000007);
	tw(0x9004, 0x00000047); msleep(5);

	{
		int t;
		u32 c0 = 0;

		for (t = 0; t < 40; t++) {
			c0 = rd(0x9004);
			if (c0 & 0x80u)
				break;
			msleep(5);
		}
		mmu_pte_ok = !!(c0 & 0x80u);
		pci_info(pdev_own, "mmpref: DMA_CONFIG0 = %08x after %d polls -> PTE pre-fetch %s (0x9008 = %08x)\n",
			 c0, t + 1, mmu_pte_ok ? "SET" : "NEVER ASSERTED", rd(0x9008));
	}
	tw(0x0fe4, 0x000003ff);
	tw(0x1304c, 0x00000002);
	tw(0x131f4, 0x00000000);
	if (!mmu_pte_ok) {
		pci_err(pdev_own, "PTE pre-fetch never asserted: the MMU has not translated our page tables, so no capture can produce data. Skipping the VI start - this is the reference driver's 'Error: PTE pre-fetch failed!' (notes/399).\n");
		return;
	}
	v = rd(0x0000);
	if (clkext5) {

		tw(0x1304c, 0x00000002u);
		tw(0x131f4, 0x00000000u);
		pci_info(pdev_own, "clkext5: CGU_FS1_5 = 2 and CGU_ESR_5 = 0 written immediately before the VI start word, per reference saa716x_vip.c:324 + saa716x_cgu.c:206 (notes/513)\n");
	}
	tw(0x0000, v | 0xd0020000u);
	vi_start_word_print(rd(0x0000));
	vi_state_dump("after the ladder");
}

static void stream_units(void)
{

	pci_info(pdev_own, "stream_units: the video client brings up no audio units - AI1 belongs to the audio client\n");
}

static void msi_mask(void)
{
	tw(0xafe8, 0x01001001);
	tw(0xafe8, 0x00000401);
	tw(0xafe0, 0x01001000);
	tw(0xafe8, 0x00000800);
	tw(0xafe4, 0x00060000);
	writel(0, mmio + 0xafc8); writel(0, mmio + 0xafcc);
	pci_info(pdev_own, "msi: mask applied, ENA_L readback 0xafd8 = %08x ENA_H 0xafdc = %08x (vendor: 00000c01)\n",
		 rd(0xafd8), rd(0xafdc));
}

static const struct { u32 first, last, val; } scr13_sr[] = {
	{ 0x13000, 0x13034, 1 },     { 0x13038, 0x13048, 0 },
	{ 0x1304c, 0x1304c, 2 },     { 0x13050, 0x13064, 0 },
	{ 0x13068, 0x13068, 9 },     { 0x1306c, 0x130a4, 0 },
	{ 0x130a8, 0x130b8, 1 },     { 0x130bc, 0x130bc, 9 },
	{ 0x130c0, 0x130d4, 1 },     { 0x130d8, 0x130d8, 0x25 },
	{ 0x130dc, 0x13140, 1 },     { 0x13144, 0x13144, 0 },
	{ 0x13148, 0x1316c, 3 },     { 0x13170, 0x13170, 3 },
	{ 0x13174, 0x13180, 2 },     { 0x13184, 0x1318c, 3 },
	{ 0x13190, 0x13198, 2 },     { 0x1319c, 0x131a4, 2 },
	{ 0x131a8, 0x131a8, 3 },     { 0x131ac, 0x131ac, 2 },
	{ 0x131b0, 0x131f0, 1 },
	{ 0x131f4, 0x131f4, 0 },     { 0x131f8, 0x1320c, 1 },
	{ 0x13210, 0x13214, 0 },
};

static void cgu_chart(void)
{
	size_t r;
	int a = 0, b = 0;

	for (r = 0; r < ARRAY_SIZE(scr13_sr); r++) {
		u32 off;

		for (off = scr13_sr[r].first; off <= scr13_sr[r].last; off += 4) {
			w(off, scr13_sr[r].val);
			a++;
			if (off <= 0x130fc) {
				w(off + 0x400, scr13_sr[r].val);
				b++;
			}
		}
	}
	pci_info(pdev_own, "scr13: %d clock words written, scr13b: %d mirrored onto 0x13400-0x134fc\n",
		 a, b);
}

static irqreturn_t vi_irq(int irq, void *data)
{
	u32 s0, s1;

	atomic_inc(&msi_count);
	s0 = rd(0xafc0);
	s1 = rd(0xafc4);
	if (s0 & 0x001u) {
		u32 vs0 = rd(0x0fe0);

		if (!READ_ONCE(m1_streaming)) {

			m1_pdiscard++;
		} else if (m1_pend_tail - m1_pend_head < M1_PEND) {
			m1_pend_vs[m1_pend_tail % M1_PEND] = vs0;
			m1_pend_tail++;
		} else {
			m1_pover++;
		}
		atomic_inc(&msi_tagack);

		if (READ_ONCE(m1_streaming))
			schedule_work(&m1_cap_work);
	}
	if (!msi_first_seen) {
		msi_first_seen = true;
		msi_first_s0 = s0;
		msi_first_s1 = s1;
	}
	{
		int b;

		for (b = 0; b < 32; b++) {
			if (s0 & (1u << b))
				msi_bits[b]++;
			if (s1 & (1u << b))
				msi_bits_h[b]++;
		}
	}
	writel(s0, mmio + 0xafc8);
	writel(s1, mmio + 0xafcc);

	if (serv_ms > 0 && READ_ONCE(serv_active)) {
		if (s0 & 0x001u)
			schedule_work(&serv_work);
	}
	return IRQ_HANDLED;
}

static int jam_watch, jam_ticks = 3, jam_max = 3;
static int jam_last_tagack, jam_ticks_n, jam_restarts;
static u32 jam_last_vs;
static bool jam_have, jam_reported;
module_param(jam_watch, int, 0444);
MODULE_PARM_DESC(jam_watch, "Watch for a VI that has stopped delivering lines while the stream is still up, and apply the vendor monitor's restart. The condition comes from our own record, not from a guess: 0x0fe0 reading the SAME value across consecutive service ticks while the TAGACK counter also stops advancing. Bit 31 by itself is NOT the signature - healthy passes carry 0x0fe0 values like e0830000 and e0ac0000 routinely, and the first version of this watch fired twice on a healthy stream for exactly that reason. 1 = report only. 2 = also issue the vendor restart trio, the same three writes the WIN_SEQBRK branch above makes. Default 0 = off.");

module_param(jam_ticks, int, 0444);
MODULE_PARM_DESC(jam_ticks, "Service ticks the condition must hold before the watch acts or reports. 3 at serv_ms=30 is about 90 ms. Default 3.");
module_param(jam_max, int, 0444);
MODULE_PARM_DESC(jam_max, "Restart budget for the jam watch per module load. notes/340 recorded a revive storm that wedged the card, so the watch cannot be allowed to restart indefinitely. Default 3.");

static void serv_func(struct work_struct *work)
{
	int brk_before = atomic_read(&serv_breaks);

	u32 bm, idx, p1, b5, vs;

	if (!READ_ONCE(serv_active) || !mmio)
		return;
	if (serv_ms > 0 && time_before(jiffies, READ_ONCE(serv_next)))
		return;
	if (serv_ms > 0)
		WRITE_ONCE(serv_next, jiffies + msecs_to_jiffies(serv_ms));

	bm = rd(0x8000);

	idx = ((bm >> 3) + 1) & 7;
	p1 = rd(0x0344);
	b5 = rd(0x0354);
	tw(0x0344, p1);
	tw(0x0354, b5);

	vs = rd(0x0fe0);
	if (vs & 0x00000080) {
		tw(0x0fe8, 0x000003fe);
		tw(0x0000, 0x00010000);
		tw(0x0000, 0xd0020000u);
		atomic_inc(&serv_breaks);
		atomic_inc(&m1_brk_run);
	}
	if (!jam_watch) {
		jam_ticks_n = 0;
		jam_reported = false;
		jam_have = false;
	} else {
		int now = atomic_read(&msi_tagack);

		if (jam_have && vs == jam_last_vs && now == jam_last_tagack) {
			if (++jam_ticks_n >= jam_ticks && !jam_reported) {
				jam_reported = true;
				if (jam_watch >= 2 && jam_restarts < jam_max) {
					jam_restarts++;
					tw(0x0fe8, 0x000003fe);
					tw(0x0000, 0x00010000);
					tw(0x0000, 0xd0020000u);
					pci_warn(pdev_own, "jam watch: 0x0fe0 = %08x unchanged and TAGACK frozen at %d for %d service tick(s). The vendor monitor restarts the VI here; the trio is issued, restart %d of %d allowed this load.\n",
						 vs, now, jam_ticks, jam_restarts, jam_max);
				} else {
					pci_warn(pdev_own, "jam watch: 0x0fe0 = %08x unchanged and TAGACK frozen at %d for %d service tick(s); watch-only, no restart%s.\n",
						 vs, now, jam_ticks,
						 jam_restarts >= jam_max ? " (restart budget already spent this load)" : "");
				}
			}
		} else {
			jam_ticks_n = 0;
			jam_reported = false;
		}
		jam_last_vs = vs;
		jam_last_tagack = now;
		jam_have = true;
	}
	{
		int runs;

		if (atomic_read(&serv_breaks) == brk_before)
			atomic_set(&m1_brk_run, 0);
		atomic_inc(&serv_runs);
		runs = atomic_read(&serv_runs);
		if (runs % 60 == 1)
			pci_info(pdev_own, "serv: %d run(s), %d saw WIN_SEQBRK and re-armed, %d triggered with TAGACK bit0 CLEAR; 0x8000 = %08x -> idx %u, 0x0fe0 = %08x\n",
				 runs, atomic_read(&serv_breaks),
				 atomic_read(&serv_nobit0), bm, idx, vs);
	}
}

static u8 *snap_buf;

static void snap_buffer(const char *tag)
{
	snap_buf = vmalloc(dma_sz);
	if (!snap_buf) {
		pci_info(pdev_own, "buffer snapshot refused (vmalloc %zu KiB): the whole-buffer delta will not run\n",
			 dma_sz / 1024);
		return;
	}
	memcpy(snap_buf, dma_v, dma_sz);
	pci_info(pdev_own, "buffer snapshot taken at the %s point (%zu KiB)\n", tag, dma_sz / 1024);
}

static void buffer_delta(const char *tag)
{
	size_t blocks = dma_sz >> 16, i, total = 0;

	if (!snap_buf)
		return;
	for (i = 0; i < blocks; i++) {
		const u8 *a = snap_buf + (i << 16);
		const u8 *b = (const u8 *)dma_v + (i << 16);
		size_t j, n = 0;

		for (j = 0; j < 65536; j++)
			if (a[j] != b[j])
				n++;
		total += n;
		if (n)
			pci_info(pdev_own, "buffer delta: block %2zu (offset %06zx): %zu byte(s) changed [%s]\n",
				 i, i << 16, n,
				 (i == 0 || i == (blocks - 1)) ? "this block holds our own page tables" : "not written by us");
	}
	pci_info(pdev_own, "buffer delta %s: %zu byte(s) changed anywhere in the %zu KiB buffer\n",
		 tag, total, dma_sz / 1024);
}

static void honesty_sample(const char *stage)
{

	static u8 prev_rows[M1_MAX_ROWS * 16];
	static bool have_rows;
	static unsigned int hist[256];
	const u8 *p = (const u8 *)dma_v + DATA_OFF;
	unsigned long topn = 0;
	int distinct = 0, top = 0, rows = 0;
	bool comparable = have_rows;
	size_t i;

	memset(hist, 0, sizeof(hist));
	for (i = 0; i < PAYLOAD_BYTES; i++)
		hist[p[i]]++;
	for (i = 0; i < 256; i++) {
		if (hist[i])
			distinct++;
		if (hist[i] > topn) {
			topn = hist[i];
			top = (int)i;
		}
	}
	for (i = 0; i < (int)m1_fh && i < M1_MAX_ROWS; i++) {
		const u8 *row = p + i * PITCH_BYTES;

		if (have_rows && memcmp(prev_rows + i * 16, row, 16))
			rows++;
		memcpy(prev_rows + i * 16, row, 16);
	}
	have_rows = true;

	{
		static u8 snap[4096];
		static bool snap_ok;
		size_t first = PAYLOAD_BYTES, last = 0, nw = 0, ch = 0, np = 0;
		int q;

		if (!snap_ok) {
			memset(snap, SENTINEL, sizeof(snap));
			snap_ok = true;
		}
		for (i = 0; i < PAYLOAD_BYTES; i++) {
			if (p[i] != SENTINEL) {
				if (first == PAYLOAD_BYTES)
					first = i;
				last = i;
				nw++;
			}
		}

		for (i = 0; i + 1 < PAYLOAD_BYTES; i += 2) {
			if (p[i] != SENTINEL || p[i + 1] != SENTINEL)
				np++;
		}
		for (q = 0; q < 4096; q++) {
			if (snap[q] != p[q])
				ch++;
		}
		memcpy(snap, p, sizeof(snap));
		pci_info(pdev_own, "frontier %s: %lu of %zu sentinel-pair word(s) written, %lu non-sentinel byte(s), payload span %06zx..%06zx; first 4096 bytes changed since the previous sample = %zu\n",
			 stage, np, (size_t)(PAYLOAD_BYTES / 2), nw, nw ? first : 0, nw ? last : 0, ch);
	}
	pci_info(pdev_own, "payload %s: distinct byte values = %d, most common 0x%02x at %lu of %d bytes, still holding the 0x%02x sentinel at %lu byte(s), rows changed = %d of %d (-1 = first sample, nothing to compare)%s\n",
		 stage, distinct, top, topn, PAYLOAD_BYTES, SENTINEL,
		 (unsigned long)hist[SENTINEL], comparable ? rows : -1, (int)m1_fh,
		 (distinct < 32 || hist[0x40] > (unsigned int)(PAYLOAD_BYTES * 9 / 10)) ?
		 " - FLAT FIELD, the pass-102523 signature (note 454)" : "");
}

static void stream_rearm_both(void)
{
	if (start_unit1) {
		tw(0x7004, 0x80000000u);
		tw(0x701c, 0x00000000u);
		tw(0x7008, 0x00000000u);
		tw(0x7004, 0x30000000u);
		tw(0x700c, 0x00000200u);
		tw(0x7014, 0x01600000u);
		tw(0x7018, 0x01600000u);
		tw(0x7020, 0x0000000fu);
		tw(0x7004, 0x300000f0u);
		tw(0x7004, 0x400000f0u);
	}
	atomic_inc(&rearm_count);
}

static void hold_run(void)
{
	int slices = hold_ms / 250, i, prev_msi = atomic_read(&msi_tagack);

	if (slices < 1)
		slices = 1;
	WRITE_ONCE(serv_next, jiffies);
	WRITE_ONCE(rearm_next, jiffies + msecs_to_jiffies(rearm_ms > 0 ? rearm_ms : 500));
	WRITE_ONCE(serv_active, true);
	pci_info(pdev_own, "serv: armed. The completion service now runs from the MSI handler, at most one service per %d ms; nothing else drives the ring (probe.c:2931)\n",
		 serv_ms);
	for (i = 1; i <= slices; i++) {
		int now, delta;
		u32 vs;

		msleep(250);
		now = atomic_read(&msi_tagack);
		delta = now - prev_msi;
		prev_msi = now;
		win_total++;
		if (delta > 0)
			win_live++;
		vs = rd(0x0fe0);
		poll_total++;
		if (vs & 0x00000080)
			poll_breaks++;
		if (i == 1) {

			exp_gate(1);
			pci_info(pdev_own, "e21hold: slave 0x98 reg 0x21 raised once, at the start of capture (spec 457 s7)\n");
		}
		pci_info(pdev_own, "hold %4d ms: TAGACK %d (+%d this window) 0x0fe0 = %08x [lines=%u fid_aux=%u fid_vid=%u%s] 0x0000 = %08x 0x8000 = %08x serviced=%d breaks=%d\n",
			 i * 250, now, delta, vs,
			 (vs >> 16) & 0xfff, (vs >> 31) & 1, (vs >> 30) & 1,
			 (vs & 0x100) ? " VID_OVRFLW" : "",
			 rd(0x0000), rd(0x8000),
			 atomic_read(&serv_runs), atomic_read(&serv_breaks));
		if (vi_retry > 0 && vi_retries_done < vi_retry &&
		    (vs & 0x0fff0000u) == 0x08000000u && win_live == 0) {
			vi_retries_done++;
			pci_info(pdev_own, "vi_retry #%d: TAGACK still 0 and 0x0fe0 pinned at the dead signature - issuing the vendor stop/ack/restart trio (notes/507)\n", vi_retries_done);
			tw(0x0fe8, 0x000003fe);
			tw(0x0000, 0x00010000);
			msleep(20);
			tw(0x0000, 0xd0020000u);
		}
		if (geomrefresh > 0 && i > 0 && (i * 250) % geomrefresh < 250) {
			static const u32 geom[] = { 0x0344, 0x0354, 0x0300, 0x0304, 0x0140, 0x0144 };
			size_t gi;

			for (gi = 0; gi < ARRAY_SIZE(geom); gi++)
				tw(geom[gi], rd(geom[gi]));
			if (i == 2 || geom_dbg)
				pci_info(pdev_own, "geomrefresh: geometry re-written from live read-backs (notes/511)\n");
		}
		if (geomcycle > 0 && i > 0 && (i * 250) % (geomcycle * 1000) == 0) {

			static const u32 gp[][5] = {
				{ 0x00880002u, 0x035800f2u, 0x02d000f0u, 0x800020a1u, 0x00004001u },
				{ 0x00860000u, 0x035600f0u, 0x02d000f0u, 0x800020a0u, 0x01004001u },
				{ 0x008e0000u, 0x035e0120u, 0x02d00120u, 0x800020a1u, 0x00004001u },
				{ 0x008c0000u, 0x035c0120u, 0x02d00120u, 0x800020a0u, 0x01004001u },
			};
			static const u32 gofs[5] = { 0x0140, 0x0144, 0x0304, 0x0300, 0x0100 };
			static u32 gstep;

			if (gstep < ARRAY_SIZE(gp)) {
				size_t gi;

				pci_info(pdev_own, "geomcycle: preset %u: 0x0140 %08x -> %08x, 0x0144 %08x -> %08x, 0x0304 %08x -> %08x, 0x0300 %08x -> %08x, 0x0100 %08x -> %08x (notes/528)\n",
					gstep + 1, rd(0x0140), gp[gstep][0], rd(0x0144), gp[gstep][1],
					rd(0x0304), gp[gstep][2], rd(0x0300), gp[gstep][3],
					rd(0x0100), gp[gstep][4]);
				for (gi = 0; gi < ARRAY_SIZE(gofs); gi++)
					tw(gofs[gi], gp[gstep][gi]);
				gstep++;
			}
		}
		if (lshrink > 0) {

			static u32 lshr_strikes;
			static u32 lshr_done;

			if (vs & 0x00000080u) {
				if (++lshr_strikes >= 10) {
					u32 la = rd(0x0140), lb = rd(0x0144);

					lshr_strikes = 0;

					if (lshrink >= 2) {
						if ((la >> 16) >= 4)
							tw(0x0140, (la & 0x0000ffffu) | ((la - 4) << 16));
						if ((lb >> 16) >= 4)
							tw(0x0144, (lb & 0x0000ffffu) | ((lb - 4) << 16));
					} else if ((lb & 0x0000ffffu) >= 4) {
						tw(0x0144, (lb & 0xffff0000u) | ((lb - 4) & 0x0000ffffu));
					}
					pci_info(pdev_own, "lshrink #%u (%s): 0x0140 %08x -> %08x, 0x0144 %08x -> %08x (notes/749: low half of 0x0144 is the height)\n",
						lshr_done + 1, lshrink >= 2 ? "high-half walk" : "height",
						la, rd(0x0140), lb, rd(0x0144));
					lshr_done++;
				}
			} else {
				lshr_strikes = 0;
			}
		}
		if (ladder_retry > 0 && ladder_retries_done < ladder_retry &&
		    (vs & 0x0fff0000u) == 0x08000000u && win_live == 0) {
			ladder_retries_done++;
			pci_info(pdev_own, "ladder_retry #%d: re-running the whole VI start ladder (notes/508)\n", ladder_retries_done);
			ladder_run(1);
		}
		if (rearm_ms > 0 && !time_before(jiffies, READ_ONCE(rearm_next))) {
			WRITE_ONCE(rearm_next, jiffies + msecs_to_jiffies(rearm_ms));
			stream_rearm_both();
		}
		if (i % 2 == 0)
			honesty_sample("mid-hold");
	}
	WRITE_ONCE(serv_active, false);
	cancel_work_sync(&serv_work);
	pci_info(pdev_own, "serv: disarmed after %d ms, %d completions serviced, %d of them saw WIN_SEQBRK; stream re-arm cycles run: %d (every %d ms, certified TW 1968-1986 pattern)\n",
		 hold_ms, atomic_read(&serv_runs), atomic_read(&serv_breaks),
		 atomic_read(&rearm_count), rearm_ms);
}

static void quiesce(void)
{
	tw(0x6004, 0);
	tw(0x7004, 0x80000000);
	tw(0x0000, 0);
	dcs_clear("after the quiesce stops, certified TW 3984");
	msleep(20);
	tw(0xafe0, 0xffffffff);
	tw(0xafe4, 0xffffffff);
	writel(rd(0xafc0), mmio + 0xafc8);
	writel(rd(0xafc4), mmio + 0xafcc);
	msleep(50);

}

static int audio_dump(void)
{
	const u8 *src;
	loff_t pos = 0;
	struct file *f;
	ssize_t got;
	u32 span = AI_DUMP_BYTES;

	if (!adump || !adump[0])
		return 0;
	if (!current->fs) {
		pci_info(pdev_own, "audiodump: not writing from kernel context - this caller has no filesystem (current->fs is NULL, so filp_open would fault). Dumps belong on the STREAMOFF and unload paths, which run in a process.\n");
		return -ECHILD;
	}

	if (!dma_v) {
		pci_info(pdev_own, "audiodump: no coherent mapping in this context, nothing to write\n");
		return 0;
	}
	if (dma_sz <= AI_REACH_OFF) {
		pci_warn(pdev_own, "audiodump: the AI reach point buffer+0x%x is past the end of a %u KiB buffer, skipping\n",
			 AI_REACH_OFF, (unsigned int)(dma_sz / 1024));
		return -EOVERFLOW;
	}
	if (span > dma_sz - AI_REACH_OFF) {
		pci_warn(pdev_own, "audiodump: %u of %u bytes clamped to fit the core's buffer\n",
			 span - (u32)(dma_sz - AI_REACH_OFF), span);
		span = (u32)(dma_sz - AI_REACH_OFF);
	}
	src = (const u8 *)dma_v + AI_REACH_OFF;
	f = filp_open(adump, O_WRONLY | O_CREAT | O_TRUNC, 0644);
	if (IS_ERR(f)) {
		pci_warn(pdev_own, "audiodump: cannot open %s: %ld\n", adump, PTR_ERR(f));
		return -EIO;
	}
	got = kernel_write(f, src, span, &pos);
	pci_info(pdev_own, "audiodump: wrote %zd of %u audio bytes (buffer+0x%x) to %s\n",
		 got, span, AI_REACH_OFF, adump);
	filp_close(f, NULL);
	return got == (ssize_t)span ? 0 : -EIO;
}

static int dump_and_verify(void)
{
	const u8 *src;
	u8 head[16], tail[16], fhead[16], ftail[16];
	loff_t pos = 0, p1 = 0, p2 = 0;
	struct file *f;
	ssize_t got;
	int i, ok = 1;

	if (!current->fs) {
		pci_info(pdev_own, "dmadumpfile: not writing from kernel context - this caller has no filesystem (current->fs is NULL, so filp_open would fault). Dumps belong on the STREAMOFF and unload paths, which run in a process.\n");
		return -ECHILD;
	}
	if (!dump || !dump[0]) {
		pci_info(pdev_own, "dmadumpfile: dump= is empty, no file written\n");
		return 0;
	}
	src = (const u8 *)dma_v + DATA_OFF;
	f = filp_open(dump, O_WRONLY | O_CREAT | O_TRUNC, 0644);
	if (IS_ERR(f)) {
		pci_warn(pdev_own, "dmadumpfile: cannot open %s: %ld\n", dump, PTR_ERR(f));
		return -EIO;
	}
	got = kernel_write(f, src, PAYLOAD_BYTES, &pos);
	pci_info(pdev_own, "dmadumpfile: wrote %zd of %d payload bytes (buffer+0x%x) to %s\n",
		 got, PAYLOAD_BYTES, DATA_OFF, dump);
	filp_close(f, NULL);
	if (got != PAYLOAD_BYTES)
		return -EIO;
	f = filp_open(dump, O_RDONLY, 0);
	if (IS_ERR(f)) {
		pci_warn(pdev_own, "dmadumpfile: cannot re-open %s for verify: %ld\n", dump, PTR_ERR(f));
		return -EIO;
	}
	p2 = (loff_t)(PAYLOAD_BYTES - sizeof(tail));
	if (kernel_read(f, fhead, sizeof(fhead), &p1) != sizeof(fhead) ||
	    kernel_read(f, ftail, sizeof(ftail), &p2) != sizeof(ftail)) {
		pci_warn(pdev_own, "dmadumpfile: verify read short on %s\n", dump);
		filp_close(f, NULL);
		return -EIO;
	}
	filp_close(f, NULL);
	memcpy(head, src, sizeof(head));
	memcpy(tail, src + PAYLOAD_BYTES - sizeof(tail), sizeof(tail));
	for (i = 0; i < 16; i++) {
		if (fhead[i] != head[i] || ftail[i] != tail[i])
			ok = 0;
	}
	pci_info(pdev_own, "dmadumpfile verify %s: src first %*ph  src last %*ph  |  file first %*ph  file last %*ph  -> %s\n",
		 dump, 16, head, 16, tail, 16, fhead, 16, ftail, ok ? "MATCH" : "MISMATCH");
	return ok ? 0 : -EIO;
}

static void report_and_verdict(int bringup_ok, unsigned long elapsed_ms)
{
	int total_msi = atomic_read(&msi_count);
	int per_min = elapsed_ms ? (int)((u64)total_msi * 60000 / elapsed_ms) : 0;
	int duty_pct = win_total ? win_live * 100 / win_total : 0;

	int tagack_per_min = elapsed_ms ?
		(int)((u64)atomic_read(&msi_tagack) * 60000 / elapsed_ms) : 0;
	bool msi_ok = tagack_per_min >= 1000;
	bool duty_ok = duty_pct >= 90;
	bool brk_ok = poll_total && poll_breaks * 50 <= poll_total;
	bool honest;
	const u8 *p = (const u8 *)dma_v + DATA_OFF;
	unsigned long sent = 0;
	size_t i;

	static u8 seen[256];
	static u8 cseen[256];
	int distinct = 0;

	static const size_t LINE_BYTES = 1440;
	int lines_full[2] = { 0, 0 }, lines_sent[2] = { 0, 0 }, ln;

	int chroma_distinct = 0, luma_min = 255, luma_max = 0;

	static const size_t TAG_BYTES = 4;
	int NLINES = (int)(PAYLOAD_BYTES / LINE_BYTES);
	int tagged = 0, hdr, dbytes;

	for (ln = 0; ln < NLINES; ln++)
		if (p[(size_t)ln * LINE_BYTES] == 0x00 && p[(size_t)ln * LINE_BYTES + 1] == 0xff &&
		    p[(size_t)ln * LINE_BYTES + 3] == 0x00)
			tagged++;
	hdr = tagged * 2 >= NLINES ? (int)TAG_BYTES : 0;
	dbytes = (int)LINE_BYTES - hdr;

	memset(seen, 0, sizeof(seen));
	memset(cseen, 0, sizeof(cseen));
	for (i = 0; i < PAYLOAD_BYTES; i++) {
		if (p[i] == SENTINEL)
			sent++;
		if (!seen[p[i]]) {
			seen[p[i]] = 1;
			distinct++;
		}
	}
	for (ln = 0; ln < NLINES; ln++) {
		const u8 *lp = p + (size_t)ln * LINE_BYTES + hdr;
		size_t q;
		unsigned long s = 0;

		for (q = 0; q < (size_t)dbytes; q++) {
			if (lp[q] == SENTINEL)
				s++;
			if ((q & 3) == 1 && !cseen[lp[q]]) {
				cseen[lp[q]] = 1;
				chroma_distinct++;
			}
			if ((q & 1) == 0) {
				if (lp[q] < luma_min)
					luma_min = lp[q];
				if (lp[q] > luma_max)
					luma_max = lp[q];
			}
		}
		if (s == (unsigned long)dbytes)
			lines_sent[ln & 1]++;
		else if (s == 0)
			lines_full[ln & 1]++;
	}
	honest = distinct >= 64 && sent * 20 <= PAYLOAD_BYTES &&

		lines_sent[0] == 0 && lines_sent[1] == 0 &&

		chroma_distinct >= 64;

	pci_info(pdev_own, "=== M0 summary (spec 457 s14) ===\n");
	pci_info(pdev_own, "MMU gate: PTE pre-fetch (0x9004 bit 7) %s; 0x9004 = %08x 0x9008 = %08x at the end (a streaming healthy card idles at 0xdf/0xc7)\n",
		 mmu_pte_ok ? "SET" : "NEVER ASSERTED", rd(0x9004), rd(0x9008));
	{
		static const char * const nm[32] = {
			"TAGACK VI0_0", "END VI0_0", "START VI0_0", "OVRF VI0_0",
			"TAGACK VI0_1", "END VI0_1", "START VI0_1", "OVRF VI0_1",
			"TAGACK VI1_0", "END VI1_0", NULL, "AI_1",
		};
		int b;
		char line[200];
		int k = 0;

		k += snprintf(line + k, sizeof line - k, "MSI source bits (INT_STATUS_L 0xafc0), first sample = %08x/%08x:",
			      msi_first_s0, msi_first_s1);
		for (b = 0; b < 32 && k < (int)sizeof line - 24; b++)
			if (msi_bits[b])
				k += snprintf(line + k, sizeof line - k, " bit%d%s=%llu", b,
					      nm[b] ? " " : "", msi_bits[b]);
		pci_info(pdev_own, "%s\n", line);
		k = 0;
		snprintf(line, sizeof line, "MSI source bits (INT_STATUS_H 0xafc4), same interrupts counted in the high word:");
		for (b = 0; b < 32; b++)
			if (msi_bits_h[b])
				k += snprintf(line + k, sizeof line - k, " Hbit%d=%llu", b, msi_bits_h[b]);
		if (k)
			pci_info(pdev_own, "%s (H17|H18 = I2CINT_0|I2CINT_1, the pair the certified TW 695 ENA_SET_H arms)\n", line);
	}
	pci_info(pdev_own, "MSI interrupts seen on this endpoint: %d in %lu ms = %d per minute\n",
		 total_msi, elapsed_ms, per_min);

	pci_info(pdev_own, "VI buffer completions (TAGACK VI0_0, INT_STATUS_L bit0): %d in %lu ms = %d per minute\n",
		 atomic_read(&msi_tagack), elapsed_ms, tagack_per_min);
	pci_info(pdev_own, "ring duty: %d of %d windows of 250 ms saw at least one completion = %d%%\n",
		 win_live, win_total, duty_pct);
	pci_info(pdev_own, "completion service: %d runs, %d of them took the WIN_SEQBRK stop/start branch\n",
		 atomic_read(&serv_runs), atomic_read(&serv_breaks));
	pci_info(pdev_own, "VI_STATUS polls: WIN_SEQBRK (bit 7) set in %d of %d reads\n",
		 poll_breaks, poll_total);
	pci_info(pdev_own, "payload format: %d of %d lines begin with a 00 ff nn 00 tag -> %s (%d data bytes per line%s); TAGACK, ring duty and the sentinel count cannot see this difference (notes/539)\n",
		 tagged, NLINES, hdr ? "TAGGED, a different DMA format" : "packed, as the certified recipe delivers",
		 dbytes, hdr ? ", not 1440" : "");
	pci_info(pdev_own, "payload honesty: %d distinct byte values, %lu byte(s) still the 0x%02x sentinel of %d\n",
		 distinct, sent, SENTINEL, PAYLOAD_BYTES);
	pci_info(pdev_own, "payload fields (%d lines per field): even field %d lines entirely clean / %d entirely sentinel, odd field %d clean / %d sentinel - a one-field capture is invisible to the byte count (notes/539)\n",
		 m1_mode->interlaced ? m1_mode->h / 2 : m1_mode->h,
		 lines_full[0], lines_sent[0], lines_full[1], lines_sent[1]);
	pci_info(pdev_own, "payload colour: %d distinct chroma values, luma %d..%d - a broken colour path leaves the ring, the duty and the sentinel count clean (notes/539; packed capturing passes measure 138-182 chroma values, WA-no-0b measures 5)\n",
		 chroma_distinct, luma_min, luma_max);
	pci_info(pdev_own, "M0 verdict: TAGACK VI0_0 completions in the thousands per minute -> %s; ring duty near 1.0 -> %s; WIN_SEQBRK near 0 -> %s; payload is not a flat field -> %s; bring-up completed -> %s\n",
		 msi_ok ? "PASS" : "FAIL", duty_ok ? "PASS" : "FAIL",
		 brk_ok ? "PASS" : "FAIL", honest ? "PASS" : "FAIL",
		 bringup_ok ? "PASS" : "FAIL");
	if (!bringup_ok)
		pci_err(pdev_own, "M0 stopped before the capture start: the front end was not serviceable (see the i2c errors above)\n");
}

static int m1 = 1;
module_param(m1, int, 0444);
MODULE_PARM_DESC(m1, "1 (default, notes/699) = after the ladder, register /dev/videoN and return WITHOUT running the timed hold, the quiesce or the payload dump. Capture then starts on VIDIOC_STREAMON and stops on STREAMOFF (see stop_off); the endpoint is stopped at rmmod. 0 = the old M0 one-shot pass, kept so the passes in notes/537-542 stay reproducible and so the hold/quiesce experiments can still be run; it registers no node, so nothing can capture through it.");

static int m1_nbufs = 4;
module_param(m1_nbufs, int, 0444);
MODULE_PARM_DESC(m1_nbufs, "M1: default number of V4L2 capture buffers the queue sets up when the application does not ask (clamped 2..8). notes/543.");

static int m1_field;
module_param(m1_field, int, 0444);
MODULE_PARM_DESC(m1_field, "M1 field metadata. 0 (default) = every buffer says V4L2_FIELD_INTERLACED, which is what the payload measurably is: both fields are present in the window (the verdict line 'payload fields: even N clean, odd M clean' is the evidence). 1 = report V4L2_FIELD_ALTERNATE with the field chosen by 0x0fe0 bit 30 (fid_vid) at completion; MEASURED since that was written (notes/548): bit 30 SET accompanies the completion that rewrites the ODD row parity (the bottom field), CLEAR the even rows (the top field), and the top field lands first. So mode 1 labels each buffer by the bit that was set at its copy: a buffer copied at a SET completion holds top-then-bottom from one transmitted frame (TB); one copied at a CLEAR completion holds a top field newer than the bottom field it still carries, which is BT - that ordering inversion is the real difference between m1_frame=1 and m1_frame=2, and mode 1 is how it becomes visible to an application. Still not the shipping default: with m1_frame=2 every buffer is a whole frame in TB order, so plain _TB is the honest answer for every buffer.");

static int m1_restart;
module_param(m1_restart, int, 0444);
MODULE_PARM_DESC(m1_restart, "M1: 1 = at ring-arm time, issue the vendor's stop/ack/restart trio (0x0fe8 = 3fe, 0x0000 = 00010000, 0x0000 = d0020000) that vi_retry uses, in case the VI stalled at the one buffer it delivered between the ladder and STREAMON. Default 0 = do nothing beyond arming the service, i.e. the same writes the certified hold issues and nothing else. notes/543 records which one worked.");

static int m1_arm = 1;
module_param(m1_arm, int, 0444);
MODULE_PARM_DESC(m1_arm, "M1: where the capture ring is armed. 1 (default) = at the END OF THE LADDER, the position hold_run() has always occupied: serv_active, the slave 0x98 reg 0x21 raise, and the stream-unit re-arm cadence all start there, and VIDIOC_STREAMON only decides whether buffers are handed to an application. 0 = the first M1 attempt (pass m1p-190918): arm at STREAMON instead, which measured ZERO completions serviced, because the service is MSI-driven and by then the ring was already quiet - a chicken-and-egg stall. notes/540 measured that a closed 0x98 gate by itself reproduces the dead signature, and every capturing pass in notes/537-542 armed the ring within one 250 ms slice of the doorbell, so 1 is the shape the evidence supports and 0 is kept only as the counter-example.");

#define M1_MAX_BUFS	8

struct m1_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head node;
};

static struct v4l2_device m1_v4l2;
static struct video_device *m1_vdev;
static struct vb2_queue m1_q;
static bool m1_registered;
static DEFINE_MUTEX(m1_lock);
static DEFINE_SPINLOCK(m1_qlock);
static LIST_HEAD(m1_queued);

static unsigned long m1_seq, m1_done, m1_empty, m1_fid0, m1_fid1, m1_short, m1_skip;
static unsigned long m1_fidlogged;

static int m1_fidlog;
module_param(m1_fidlog, int, 0444);
MODULE_PARM_DESC(m1_fidlog, "M3-p instrument: 0 (default) = silent. N = for the first N delivered buffers, print 'm1 fid: seq ... 0x0fe0 = ... fid_vid=... lines=...' at copy time. Run it with m1_frame=0 so deliveries map one-to-one onto VI completions, then compare against the row parity that tools/row-parity.py reports for the saved frames.");
static struct delayed_work m1_rearm_work;
static struct delayed_work m1_beat_work;

static int m1_beat = 1;
module_param(m1_beat, int, 0444);
MODULE_PARM_DESC(m1_beat, "M1: 1 (default) = keep the completion service beating on a timer while the ring is armed, not only when an MSI happens to arrive. The arithmetic that demanded it: control pass m0-180400 measured 1,215 completions from 121 service runs, i.e. one service run releases 10.0 completions. M1 pass m1p-193023 got 10 completions from 4 service runs, all inside one 133 us burst, because with the ring quiet no MSI schedules the service and with no service the ring stays quiet - chicken and egg again (notes/543). 0 = MSI-only servicing, the shape that pass measured.");

static int m1_beat_ms = 150;
module_param(m1_beat_ms, int, 0444);
MODULE_PARM_DESC(m1_beat_ms, "M1: period of that beat. 150 ms reproduces the control's measured service rate (121 runs in 20 s = 6.1/s), which with 10 completions per run lands on 61/s - the NTSC field rate. Faster is harmless but pointless: the ring cannot complete faster than the incoming field.");
static bool m1_ring_armed;

static bool m1_geom_stopped;

static int geom_quiesce;
module_param(geom_quiesce, int, 0444);
MODULE_PARM_DESC(geom_quiesce, "0 (default) = write the VI line-count cells with the endpoint as bring-up left it, which is the ordering m1p-223328 was certified with and is now reproduced through the node: modepass-051213 changed 720x480 to 720x240 with VIDIOC_S_FMT on a fresh load and delivered 60 fields, TAGACK 218 -> 384, MSI total 2119 -> 2285, 0 window breaks, host up. 1 = stop the endpoint with quiesce() first, the notes/787 behaviour, kept for comparison only: both passes that did it ended with the VI unable to complete a single buffer - modepass-045440 (start trio at restart, TAGACK frozen at 123) and modepass-050558 (same plus geom_retags=1, TAGACK frozen at 156). notes/787 introduced the quiesce for the theory that the freeze was an instant PCI-level event, which notes/788 (heap overrun) and notes/791 (856-byte stack frame) have both since falsified. The lifetime guard of notes/794 is independent of this switch: in either case the write is refused once the endpoint has delivered a frame.");

static int geom_retags;
module_param(geom_retags, int, 0444);
MODULE_PARM_DESC(geom_retags, "1 = when VIDIOC_STREAMON has to restart a VI that a geometry write stopped, re-post the BAM completion ring first (0x8000/0x8024 = 7 and TAG slots 0x8004 + t*4 = t*0x800, the same sequence vi_start_ladder runs at bring-up). Default 0 = restart the VI only. Needed because quiesce() clears the BAM cells and nothing in this client re-posts them, so a post-geometry STREAMON armed the ring but never completed (notes/796 §9b, modepass-045440: TAGACK frozen at 123, 0 buffers). Opt-in because writing a completion ring is a new operation on a device that has hard-hung this host six times; it is a measurement, not yet a shipped fix.");

static bool m1_geom_quiesce(const char *why)
{
	bool was = READ_ONCE(m1_ring_armed);

	if (!was)
		return false;
	if (!geom_quiesce) {
		pci_info(pdev_own, "m1 geom: geom_quiesce=0, the endpoint is NOT stopped before the line-count write (%s) - the ring stays as bring-up left it, which is the ordering m1p-223328 was certified with. 0x0000 = %08x, 0x8000 = %08x, TAGACK %d at this moment\n",
			 why, rd(0x0000), rd(0x8000), atomic_read(&msi_tagack));
		return false;
	}
	WRITE_ONCE(serv_active, false);
	WRITE_ONCE(m1_ring_armed, false);
	cancel_work_sync(&serv_work);
	cancel_delayed_work_sync(&m1_rearm_work);
	cancel_delayed_work_sync(&m1_beat_work);
	quiesce();

	m1_geom_stopped = true;
	pci_info(pdev_own, "m1 geom: the endpoint was quiesced before a geometry write (%s); the ring was armed and had serviced %d completion(s). It stays disarmed until VIDIOC_STREAMON, because writing the line-count cells under an armed endpoint is the operation that hangs the host instantly (notes/787). quiesce() also STOPPED the VI (0x0000 = 0), so the next arm has to start it again\n",
		 why, atomic_read(&serv_runs));
	return true;
}

static int geom_live = 1;
module_param(geom_live, int, 0444);
MODULE_PARM_DESC(geom_live, "1 (default since notes/797) = allow the VI line-count cells to be rewritten after this endpoint has produced a frame, as long as no buffers are allocated and the ring is not streaming. This was falsified by direct test: liveswitch-061333 streamed 720x480 to 60 buffers, changed the geometry with VIDIOC_S_FMT on the idle queue afterwards, and streamed 720x240 to another 60 buffers with 0 window breaks and 0 VI restarts, host up. notes/794's lifetime refusal was written when every geometry write was preceded by quiesce(), and notes/796 section 11 showed that quiesce - not the write - is what left the endpoint unable to complete. 0 = restore the lifetime refusal (a size requested after any delivery gets -EBUSY), kept because six boots did hard-hang and the mechanism of the traceless one (notes/793) is still unexplained.");

static bool m1_geom_busy(void)
{
	if (vb2_is_busy(&m1_q))
		return true;
	if (READ_ONCE(m1_streaming))
		return true;
	if (geom_live)
		return false;

	return m1_done > 0 || m1_runs > 0;
}

static const char *m1_last_call = "(none yet)";
static atomic_t m1_call_seq;

static void m1_note_call(const char *name)
{
	m1_last_call = name;
	atomic_inc(&m1_call_seq);
}

static void m1_counts(const char *where);
static void m1_beat_func(struct work_struct *work);
static void m1_watch_func(struct work_struct *work);
static int mst9c_presence(const char *where);
static int presence_reads, presence_changes, presence_unknown, presence_last = -1;
static struct delayed_work m1_watch_work;

static int m1_watch = 1;
module_param(m1_watch, int, 0444);
MODULE_PARM_DESC(m1_watch, "M1: 1 (default) = print the hold's 250 ms diagnostic while the ring is armed, so a pass has a TIME axis and not only totals. Pass m1p-194537 proved this was needed: 64 buffers came back at 99.7% real data with both fields, but their completion timestamps fell into two bursts (22 in 348 us, one gap of 0.999 s, then 43 in 683 us) and the totals could not say which side stalled. 0 = totals only.");

static int ameter = 1;
module_param(ameter, int, 0444);
MODULE_PARM_DESC(ameter, "M2: 1 (default, with m1_watch) = sample the AI scratch window on every 250 ms slice and print how much of it moved, how many distinct byte values it holds, and a 16-bit signed LE level (samples that are not the 0xa5a5 fill, and their peak). From C2 that window is buffer+0xc0000..0xf0000, 196608 bytes - the pages the AI tables actually map - and the meter also samples the clamp page at 0xef000 and the two 1 KiB signed-LE views (AI page 0 at 0xc0000, payload head at 0x10000), whose pair is the C2 discriminator (notes/552, notes/562 s2a, notes/564). Before C2 it sampled 262144 bytes from 0xc0000 to the end of the buffer, which included the AI page tables, and it counted the sentinel as signal (0xa5a5 = -23131), so both the region and the level numbers are not comparable across the merge. The AI0 stream unit is armed by the certified ladder in EVERY pass (TW 182-194, replay_unit), so this is not turning audio on - it is looking at a region the map has now moved. 0 = skip.");

static int m1_watch_ms = 250;
module_param(m1_watch_ms, int, 0444);

static int m1_ring_ms;

static char *mark_at = "";
module_param(mark_at, charp, 0444);
MODULE_PARM_DESC(mark_at, "Comma-separated delivered-buffer counts at which to print a loud 'm1 MARK' line, e.g. mark_at=300,900. Notes/760: presence is sampled by ring TIME (every 2 s) while the operator yanks by watching buffer TEXT, and at 30.1/s that text is unreadable - both yank passes so far could only date the action to 'around buffer 100'. With marks, the action and the CHANGE line share one axis, the delivered buffer count. Parsed at STREAMON, up to 8 marks, ignored outside a pass. Default empty = no marks.");
static unsigned long mark_list[8];
static int mark_n, mark_next;

static void mark_parse(void)
{
	const char *p = mark_at;
	char *end;

	mark_n = mark_next = 0;
	while (p && *p && mark_n < (int)ARRAY_SIZE(mark_list)) {
		unsigned long v = simple_strtoul(p, &end, 10);

		if (end == p) {
			p++;
			continue;
		}
		if (v)
			mark_list[mark_n++] = v;
		p = end;
	}
	if (mark_n) {
		int i;

		for (i = 0; i < mark_n; i++) {
			int j;

			for (j = i + 1; j < mark_n; j++)
				if (mark_list[j] < mark_list[i]) {
					unsigned long t = mark_list[i];

					mark_list[i] = mark_list[j];
					mark_list[j] = t;
				}
		}
		pci_info(pdev_own, "m1 cap: MARKS at delivered buffer count(s)");
		for (i = 0; i < mark_n; i++)
			pr_cont(" %lu", mark_list[i]);
		pr_cont(" - the pass can be run against these instead of off the wall clock\n");
	}
}

static void mark_check(void)
{
	if (!mark_n || mark_next >= mark_n)
		return;
	while (mark_next < mark_n && m1_done >= mark_list[mark_next]) {
		pci_info(pdev_own, "m1 cap: *** MARK %lu of %lu - %lu buffer(s) delivered, seq %lu, ring time %d ms ***\n",
			 mark_list[mark_next], (unsigned long)mark_n, m1_done, m1_seq,
			 m1_ring_ms);
		mark_next++;
	}
}

static int std_meter = 1;

static v4l2_std_id m1_std;
static const char *m1_std_name(v4l2_std_id s);
module_param(std_meter, int, 0444);
MODULE_PARM_DESC(std_meter, "1 (default, with m1_watch) = on the same 2 s tick as the presence sample, average the current payload window into Y/U/V means and print them only when they move or the standard changes. notes/765: VIDIOC_S_STD takes effect live, so an operator switching standards in OBS or with v4l2-ctl needs to see it land without a screenshot and an offline pass - the PAL-B run halved the luma mean (128.5 -> 60.3) and that is exactly what this line catches. Strided sample (every 16th byte, sentinel bytes skipped), not a full scan. 0 = silent.");

static int std_geom = 1;
module_param(std_geom, int, 0444);
MODULE_PARM_DESC(std_geom, "1 (default) = VIDIOC_S_STD also selects the matching VI geometry, 720x576i25 for a 50 Hz standard and 720x480i29.97 for a 60 Hz one, through the same m1_mode_apply/m1_geom_issue path VIDIOC_S_FMT uses and only while the queue is idle. notes/777: OBS shows either a Video Standard menu or Resolution/Frame Rate, never both, so with the standards menu present the standard has to complete the pairing - otherwise choosing PAL-B leaves the NTSC window over a 50 Hz front end and the picture goes cropped or black. 0 = the front end only, the notes/766 behaviour, which also clears V4L2_IN_CAP_STD on the input so OBS shows the size menus instead (notes/776).");

static int presence_watch = 1;
module_param(presence_watch, int, 0444);
MODULE_PARM_DESC(presence_watch, "1 (default, with m1_watch) = during the hold, read the notes/756 analog presence cells (slave 0x9c page 0 0x14/0x15) once every 2 s of ring time and print only when presence CHANGES, plus a final count at STREAMOFF. This is the part bind-time sampling cannot answer: whether the cell follows a cable yank while the ring is running, which is what makes it usable as a live input-status source instead of a boot snapshot. Costs one paged read pair per 2 s, and every read goes through the same recover/clear/wait sequence m1_input_apply uses, because a NACK from this slave poisons the engine for the rest of the load (notes/740). 0 = no reads at all during streaming.");
MODULE_PARM_DESC(m1_watch_ms, "M1: period of that diagnostic line, same 250 ms slice the M0 hold has always used, so the two are directly comparable (notes/543).");

static int stop_off = 1;
module_param(stop_off, int, 0444);
MODULE_PARM_DESC(stop_off, "notes/693. 1 (default) = VIDIOC_STREAMOFF also quiesces the ring: serv_active, the re-arm and beat workers all stop, so an idle card stops DMAing once the last consumer leaves. 0 = the historical behaviour, the ring belongs to the ladder and keeps running after STREAMOFF, which is what every graded hold pass relied on (m1=0 passes have no node and are unaffected either way).");
static int m1_frame = 2;
module_param(m1_frame, int, 0444);
MODULE_PARM_DESC(m1_frame, "M3 frame-boundary delivery. 0 (= M1's behaviour, kept so every pass in notes/543 stays reproducible) = deliver on every VI completion, 60.1/s. 1 = deliver only on completions where VI_STATUS (0x0fe0) bit 30 fid_vid is CLEAR. 2 = only where it is SET. The gated-away completions are counted in the 'm1 cap' line and change nothing else: the ring, the service beat and the re-arm cadence all keep running at the field rate, because that is what the incoming signal is. MEASURED, not guessed: bit 30 SET is the end of a frame, so 2 is the default. The proof is the FIRST delivered buffer, because the DMA window is prefilled with 0xa5 and the VI writes it field by field - one completion in it is half real, two in it is fully real. m1_frame=1 opened with 344,426 and 344,622 non-sentinel bytes of 691,200 (49.8/49.9 %) in passes m1p-205912 and m1p-210948; m1_frame=2 opened with 689,307 and 689,344 (99.7 %) in m1p-210042 and m1p-211106, and those were also the only passes with zero buffers under 99 %. comb could not tell the phases apart at attract-crawl speed (median 0.32 both), exactly as its sensitivity table predicts: 1-2 px of motion per field moves comb only from 0.62 to 0.75-0.95.");

static void m1_cap_more(void)
{

	if (m1_pend_head == m1_pend_tail)
		return;
	if (READ_ONCE(m1_streaming))
		schedule_work(&m1_cap_work);
}

static void m1_cap_func(struct work_struct *work)
{
	struct m1_buf *b = NULL;
	unsigned long flags;
	u32 vs;
	u8 *dst;

	if (m1_pend_head != m1_pend_tail) {
		vs = m1_pend_vs[m1_pend_head % M1_PEND];
		m1_pend_head++;
	} else {
		vs = rd(0x0fe0);
		m1_pfall++;
	}
	if (m1_pend_head != m1_pend_tail)
		m1_cap_more();
	if (m1_frame == 1 && (vs & 0x40000000u)) {
		m1_skip++;
		m1_cap_more();
		return;
	}
	if (m1_frame == 2 && !(vs & 0x40000000u)) {
		m1_skip++;
		m1_cap_more();
		return;
	}
	spin_lock_irqsave(&m1_qlock, flags);
	if (!list_empty(&m1_queued)) {
		b = list_first_entry(&m1_queued, struct m1_buf, node);
		list_del(&b->node);
	}
	spin_unlock_irqrestore(&m1_qlock, flags);
	if (!b) {
		m1_empty++;
		return;
	}
	if (vs & 0x40000000u)
		m1_fid1++;
	else
		m1_fid0++;
	if (m1_fidlog && m1_fidlogged < (unsigned long)m1_fidlog) {
		m1_fidlogged++;
		pci_info(pdev_own, "m1 fid: seq %lu 0x0fe0 = %08x fid_vid=%d lines=%u (bit30 %s)\n",
			 m1_seq, vs, (vs & 0x40000000u) ? 1 : 0, (vs >> 16) & 0xffffu,
			 (vs & 0x40000000u) ? "SET" : "clear");
	}
	dst = vb2_plane_vaddr(&b->vb.vb2_buf, 0);
	if (dst)
		m1_deliver(dst, (const u8 *)dma_v + DATA_OFF,
			     vb2_plane_size(&b->vb.vb2_buf, 0));
	else
		m1_short++;
	b->vb.vb2_buf.timestamp = ktime_get_ns();
	b->vb.sequence = m1_seq++;
	b->vb.flags = 0;
	if (m1_field)
		b->vb.field = (vs & 0x40000000u) ? V4L2_FIELD_INTERLACED_TB
					     : V4L2_FIELD_INTERLACED_BT;
	else

		b->vb.field = V4L2_FIELD_INTERLACED_TB;
	vb2_set_plane_payload(&b->vb.vb2_buf, 0,
			      min_t(size_t, (size_t)m1_img_cur(),
				    vb2_plane_size(&b->vb.vb2_buf, 0)));
	vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_DONE);
	m1_done++;
	mark_check();
	if ((m1_done % 60) == 1)
		pci_info(pdev_own, "m1 cap: %lu buffer(s) delivered, seq %lu, %lu completion(s) with no buffer queued, %lu with no vaddr, fid_vid bit30 set %lu / clear %lu, %lu completion(s) gated away by m1_frame=%d, last 0x0fe0 = %08x\n",
			 m1_done, m1_seq, m1_empty, m1_short, m1_fid1, m1_fid0, m1_skip, m1_frame, vs);

	vs = rd(0x0fe0);

	static unsigned long shown_over, shown_fall;

	if (m1_pover || m1_pfall) {

		if (m1_pover != shown_over || m1_pfall != shown_fall) {
			pci_info(pdev_own, "m1 cap: latched-phase queue overflowed %lu time(s), fell back to a live 0x0fe0 read %lu time(s); this completion is the %s field (0x0fe0 bit30 fid_vid=%d) - printed only when a new overflow happens\n",
				 m1_pover, m1_pfall,
				 (vs & 0x40000000u) ? "bottom" : "top",
				 (vs & 0x40000000u) ? 1 : 0);
			shown_over = m1_pover;
			shown_fall = m1_pfall;
		}
	}
}

static void m1_rearm_func(struct work_struct *work)
{
	int ms = rearm_ms;

	if (!READ_ONCE(m1_streaming))
		return;

	if (ms > 0)
		stream_rearm_both();
	queue_delayed_work(system_wq, &m1_rearm_work,
			   msecs_to_jiffies(ms > 0 ? ms : 500));
}

static int m1_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
			  unsigned int *nplanes, unsigned int sizes[],
			  struct device *alloc_devs[])
{
	m1_note_call("VIDIOC_REQBUFS (queue_setup)");
	(void)q; (void)alloc_devs;

	if (*nplanes)
		return sizes[0] < (size_t)m1_img_cur() ? -EINVAL : 0;
	if (!*nbufs)
		*nbufs = (unsigned int)m1_nbufs;
	if (*nbufs < 2)
		*nbufs = 2;
	if (*nbufs > M1_MAX_BUFS)
		*nbufs = M1_MAX_BUFS;
	*nplanes = 1;
	sizes[0] = (size_t)m1_img_cur();
	return 0;
}

static int m1_buf_prepare(struct vb2_buffer *vb)
{
	(void)vb;
	return 0;
}

static void m1_buf_queue(struct vb2_buffer *vb)
{
	m1_note_call("VIDIOC_QBUF (buf_queue)");

	struct m1_buf *b = container_of(vb, struct m1_buf, vb.vb2_buf);
	unsigned long flags;

	spin_lock_irqsave(&m1_qlock, flags);
	list_add_tail(&b->node, &m1_queued);
	spin_unlock_irqrestore(&m1_qlock, flags);
}

static void m1_ring_arm(const char *where)
{
	if (READ_ONCE(m1_ring_armed)) {
		pci_info(pdev_own, "m1 ring: already armed (%s)\n", where);
		return;
	}
	WRITE_ONCE(serv_next, jiffies);
	WRITE_ONCE(rearm_next, jiffies + msecs_to_jiffies(rearm_ms > 0 ? rearm_ms : 500));
	WRITE_ONCE(serv_active, true);
	WRITE_ONCE(m1_ring_armed, true);

	if (m1_geom_stopped) {
		if (geom_retags) {

			int t;

			bam0_setup();
			for (t = 0; t < 8; t++)
				tw(0x8004 + t * 4, (u32)t * 0x800u);
			pci_info(pdev_own, "m1 ring: geom_retags=1 - BAM re-posted at %s by the bring-up sequence: 0x8000 = %08x, 0x8024 = %08x, TAG slots 0-7 = 0x800*t (certified vi_start_ladder order)\n",
				 where, rd(0x8000), rd(0x8024));
		}
		tw(0x0fe8, 0x000003fe);
		tw(0x0000, 0x00010000);
		msleep(20);
		tw(0x0000, 0xd0020000u);
		m1_geom_stopped = false;
		pci_info(pdev_own, "m1 ring: the VI is restarted at %s because a geometry write stopped it - 0x0fe8 = 3fe, 0x0000 = 00010000, 20 ms, 0x0000 = d0020000 (notes/507's vendor trio)%s; 0x0000 now reads %08x, 0x8000 = %08x\n",
			 where, geom_retags ? " after a BAM re-post" : "", rd(0x0000), rd(0x8000));
	}
	if (m1_restart) {
		tw(0x0fe8, 0x000003fe);
		tw(0x0000, 0x00010000);
		msleep(20);
		tw(0x0000, 0xd0020000u);
		pci_info(pdev_own, "m1 ring: m1_restart=1, the vendor stop/ack/restart trio issued at %s\n", where);
	}
	exp_gate(1);
	pci_info(pdev_own, "m1 ring: slave 0x98 reg 0x21 raised at %s, the certified hold-slice-1 position (spec 457 s7)\n", where);
	queue_delayed_work(system_wq, &m1_rearm_work,
			   msecs_to_jiffies(rearm_ms > 0 ? rearm_ms : 500));

	if (m1_beat) {
		queue_delayed_work(system_wq, &m1_beat_work, 0);
	}
	if (m1_watch) {
		queue_delayed_work(system_wq, &m1_watch_work,
				   msecs_to_jiffies(m1_watch_ms > 0 ? m1_watch_ms : 250));
	}
	pci_info(pdev_own, "m1 ring: armed %s. Completion service armed (serv_ms=%d, timer beat every %d ms), stream re-arm every %d ms. The window is dma_v+0x%x, pitch %d, %dx%d YUYV.\n",
		 where, serv_ms, m1_beat ? m1_beat_ms : 0, rearm_ms,
		 DATA_OFF, PITCH_BYTES, m1_fw, m1_fh);

	if (sunit > 0)
		sunit_series("at ring arm - units armed, nothing streaming yet", 1);
	m1_counts("at ring arm");
}

static void m1_beat_func(struct work_struct *work)
{
	if (!READ_ONCE(m1_ring_armed) || !READ_ONCE(serv_active))
		return;
	queue_work(system_wq, &serv_work);
	queue_delayed_work(system_wq, &m1_beat_work,
			   msecs_to_jiffies(m1_beat_ms > 0 ? m1_beat_ms : 150));
}

static void m1_audio_meter(int elapsed)
{
	static u8 *prev;
	static u8 seen[256];
	const u8 *src = (const u8 *)dma_v + AI_DATA_OFF;
	const u8 *reach = (const u8 *)dma_v + AI_REACH_OFF;
	int changed = 0, distinct = 0, carry = 0, i;
	int peak = 0, samples = AI_BYTES / 2, reach_changed = 0, reach_nz = 0;
	int first = -1, last = -1;

	if (!prev) {
		prev = vmalloc(AI_BYTES + AI_REACH_BYTES);
		if (!prev)
			return;
		memcpy(prev, src, AI_BYTES);
		memcpy(prev + AI_BYTES, reach, AI_REACH_BYTES);

		if (diag)
		pci_info(pdev_own, "m1 audio %6d ms: first sample of %d bytes at buffer+0x%x taken\n",
			 elapsed, AI_BYTES, AI_DATA_OFF);
		return;
	}
	memset(seen, 0, sizeof(seen));
	for (i = 0; i < AI_BYTES; i++) {
		if (src[i] != prev[i]) {
			changed++;

			seen[src[i]] = 1;
		}
		if (src[i] != SENTINEL) {
			if (first < 0)
				first = i;
			last = i;
		}
	}

	for (i = 0; i < 256; i++)
		if (seen[i] == 1)
			distinct++;
	for (i = 0; i < samples; i++) {
		u16 w = (u16)src[2 * i] | ((u16)src[2 * i + 1] << 8);
		int v = (int)(s16)w;
		int a = v < 0 ? -v : v;

		if (w != 0xa5a5u)
			carry++;
		if (a > peak)
			peak = a;
	}
	for (i = 0; i < AI_REACH_BYTES; i++) {
		if (reach[i] != prev[AI_BYTES + i])
			reach_changed++;
		if (reach[i] != SENTINEL)
			reach_nz++;
	}
	memcpy(prev, src, AI_BYTES);
	memcpy(prev + AI_BYTES, reach, AI_REACH_BYTES);
	if (diag)
	pci_info(pdev_own, "m1 audio %6d ms: scratch buffer+0x%x (the AI mapped page 0 from C2) %d of %d byte(s) changed since the last slice, %d distinct byte values, %d of %d 16-bit LE samples carry data, peak |sample| %d\n",
		 elapsed, AI_DATA_OFF, changed, AI_BYTES, distinct, carry, samples, peak);
	if (diag)
	pci_info(pdev_own, "m1 audio %6d ms: cursor %d of %u mapped 4 KiB page(s) hold data, extent buffer+0x%x..0x%x\n",
		 elapsed, last < 0 ? 0 : (last >> 12), SAA7160_AI_PAGES,
		 AI_DATA_OFF + (first < 0 ? 0 : first), AI_DATA_OFF + (last < 0 ? 0 : last));
	if (diag)
	pci_info(pdev_own, "m1 audio %6d ms: clamp page buffer+0x%x (where an AI table index past the mapped count lands) %d of %u byte(s) changed, %d differ from the sentinel\n",
		 elapsed, AI_REACH_OFF, reach_changed, AI_REACH_BYTES, reach_nz);

	{
		static u8 *pay_prev;
		static u32 pay_off;
		const u8 *pay = (const u8 *)dma_v + DATA_OFF;
		int pay_changed = 0, pay_nz = 0, j;
		const int pay_n = 16384;

		if (!pay_prev) {
			pay_prev = vmalloc(pay_n);
			if (pay_prev) {
				memcpy(pay_prev, pay, pay_n);
				pay_off = DATA_OFF;
			}
		}
		if (pay_prev) {
			for (j = 0; j < pay_n; j++) {
				if (pay[j] != pay_prev[j])
					pay_changed++;
				if (pay[j] != SENTINEL)
					pay_nz++;
				pay_prev[j] = pay[j];
			}
			if (diag)
				pci_info(pdev_own, "m1 paymeter %6d ms: buffer+0x%x..0x%x %d of %d byte(s) CHANGED since the last slice, %d of %d differ from the 0xa5a5 sentinel - changed>0 means the VI wrote the capture buffer in this window (notes/810)\n",
					 elapsed, pay_off, pay_off + pay_n, pay_changed, pay_n, pay_nz, pay_n);
		}
	}

	{

		static const struct {
			u32 off;
			const char *name;
		} lvl[] = {
			{ AI_DATA_OFF, "AI page 0, mapped since C2" },
			{ DATA_OFF, "payload head, not AI-mapped since C2" },
		};
		const size_t lvl_n = sizeof lvl / sizeof lvl[0];
		int v;

		for (v = 0; v < (int)lvl_n; v++) {
			const u8 *q = (const u8 *)dma_v + lvl[v].off;
			long sum = 0;
			int peak = 0, fill = 0, k;

			for (k = 0; k < 512; k++) {
				u16 w = (u16)q[2 * k] | ((u16)q[2 * k + 1] << 8);
				int val = (int)(s16)w;
				int ab = val < 0 ? -val : val;

				sum += ab;
				if (ab > peak)
					peak = ab;
				if (w == 0xa5a5u)
					fill++;
			}
			if (diag)
			pci_info(pdev_own, "m1 audio %6d ms: 1 KiB signed-LE view at buffer+0x%x (%s): mean |v| %ld, peak %d over %d sample(s), %d of 512 are the 0xa5a5 fill\n",
				 elapsed, lvl[v].off, lvl[v].name, sum / 512, peak, 512, fill);
		}
	}
}

static void m1_watch_func(struct work_struct *work)
{
	static int prev_tagack, prev_msi, prev_serv, elapsed;
	u32 vs = rd(0x0fe0);
	int t = atomic_read(&msi_tagack), m = atomic_read(&msi_count);

	if (!READ_ONCE(m1_ring_armed))
		return;
	elapsed += m1_watch_ms > 0 ? m1_watch_ms : 250;
	m1_ring_ms = elapsed;
	if (diag)
	pci_info(pdev_own, "m1 watch %6d ms: TAGACK %d (+%d) 0x0fe0 = %08x [lines=%u fid_aux=%u fid_vid=%u%s] 0x0000 = %08x 0x8000 = %08x serviced=%d (+%d) INT_L = %08x INT_H = %08x\n",
		 elapsed, t, t - prev_tagack, vs,
		 (vs >> 16) & 0xfff, (vs >> 31) & 1, (vs >> 30) & 1,
		 (vs & 0x100) ? " VID_OVRFLW" : "",
		 rd(0x0000), rd(0x8000),
		 atomic_read(&serv_runs), atomic_read(&serv_runs) - prev_serv,
		 rd(0xafc0), rd(0xafc4));
	pci_info(pdev_own, "m1 last call: %s (%d capture call(s) entered since load) - if the log stops before the next watch line, this is the call that was in flight\n",
		 m1_last_call, atomic_read(&m1_call_seq));
	if (ameter)
		m1_audio_meter(elapsed);

	if (std_meter && dma_v && elapsed % 2000 == 0) {
		static long last_y = -1, last_u = -1, last_v = -1;
		static v4l2_std_id last_std;
		static bool have_last;
		const u8 *p = (const u8 *)dma_v + DATA_OFF;
		long sy = 0, su = 0, sv = 0, n = 0;
		size_t off;

		for (off = 0; off + 3 < PAYLOAD_BYTES; off += 16) {
			if (p[off] == SENTINEL || p[off + 1] == SENTINEL || p[off + 2] == SENTINEL ||
			    p[off + 3] == SENTINEL)
				continue;
			sy += p[off] + p[off + 2];
			su += p[off + 1];
			sv += p[off + 3];
			n += 2;
		}
		if (n) {
			long y = sy / n, u = su / (n / 2), v = sv / (n / 2);
			bool moved = !have_last || last_std != m1_std ||
			    (y > last_y + 4 ? true : y < last_y - 4) ||
			    (u > last_u + 3 ? true : u < last_u - 3) ||
			    (v > last_v + 3 ? true : v < last_v - 3);

			if (moved)
				pci_info(pdev_own, "m1 colour %6d ms: %s - Y %ld U %ld V %ld over %ld sample(s)%s\n",
					 elapsed, m1_std_name(m1_std), y, u, v, n,
					 have_last ? (last_std != m1_std ? " [standard changed]" : " [moved]")
						 : " [first sample]");
			last_y = y; last_u = u; last_v = v; last_std = m1_std; have_last = true;
		}
	}
	if (presence_watch && elapsed % 2000 == 0) {
		int p = mst9c_presence("hold");

		if (p < 0)
			presence_unknown++;
		else
			presence_reads++;
		if (p >= 0 && presence_last >= 0 && p != presence_last) {
			presence_changes++;
			pci_info(pdev_own, "m1 presence CHANGE at %6d ms of ring time: %s -> %s (%d sample(s) so far, %d that did not answer)\n",
				 elapsed, presence_last ? "SIGNAL" : "no signal",
				 p ? "SIGNAL" : "no signal", presence_reads,
				 presence_unknown);
		}
		if (p >= 0)
			presence_last = p;
	}
	prev_tagack = t;
	prev_msi = m;
	prev_serv = atomic_read(&serv_runs);

	if (!READ_ONCE(m1_quitting))
		queue_delayed_work(system_wq, &m1_watch_work,
				   msecs_to_jiffies(m1_watch_ms > 0 ? m1_watch_ms : 250));
}

static void m1_counts(const char *where)
{

	{
		static const char *const nm[32] = {
			"TAGACK_VI0_0", "", "", "", "", "", "", "",
			"", "", "TAGACK_AI0_0?", "TAGACK_AI1_0?",
		};
		char line[200];
		int k = 0, b;

		k += snprintf(line + k, sizeof line - k,
			      "m1 MSI bits %s: first sample = %08x/%08x,", where,
			      msi_first_s0, msi_first_s1);
		for (b = 0; b < 32 && k < (int)sizeof line - 24; b++)
			if (msi_bits[b])
				k += snprintf(line + k, sizeof line - k, " bit%d%s=%llu", b,
					      nm[b] ? " " : "", msi_bits[b]);
		pci_info(pdev_own, "%s\n", line);
		k = 0;
		snprintf(line + k, sizeof line - k, "m1 MSI bits %s (high word 0xafc4):", where);
		k += (int)strlen(line);
		for (b = 0; b < 32 && k < (int)sizeof line - 24; b++)
			if (msi_bits_h[b])
				k += snprintf(line + k, sizeof line - k, " bit%d=%llu", b,
					      msi_bits_h[b]);
		pci_info(pdev_own, "%s\n", line);
	}

	pci_info(pdev_own, "m1 counters %s: TAGACK %d, MSI total %d, serviced %d, WIN_SEQBRK re-arms %d, AI re-arms %d, 0x0fe0 = %08x [lines=%u fid_aux=%u fid_vid=%u], 0x0000 = %08x, 0x8000 = %08x\n",
		 where, atomic_read(&msi_tagack), atomic_read(&msi_count),
		 atomic_read(&serv_runs), atomic_read(&serv_breaks),
		 atomic_read(&rearm_count),
		 rd(0x0fe0),
		 (rd(0x0fe0) >> 16) & 0xfff, (rd(0x0fe0) >> 31) & 1,
		 (rd(0x0fe0) >> 30) & 1, rd(0x0000), rd(0x8000));

	if (presence_reads || presence_unknown)
		pci_info(pdev_own, "m1 presence %s: %d sampled read(s) answered, %d did not, %d change(s); last known state %s\n",
			 where, presence_reads, presence_unknown, presence_changes,
			 presence_last < 0 ? "never established" :
			 (presence_last ? "SIGNAL" : "no signal"));
}

static u8 m1_input;

static v4l2_std_id m1_std = V4L2_STD_NTSC_M;

static int std_sel;
module_param(std_sel, int, 0444);
MODULE_PARM_DESC(std_sel, "Video standard at load, numbered the way the VENDOR numbers it, because that is the numbering every note in this campaign cites: 1 (default) = NTSC-M, 2 = NTSC-M-J, 4 = NTSC-4.43, 16 = PAL-B, 32 = PAL-D, 64 = PAL-G, 128 = PAL-H, 256 = PAL-I, 512 = PAL-M, 1024 = PAL-N, 4096 = PAL-60, 8192 = SECAM-B - the single-bit values of the vendor's standard field at device+0x5cd4 (INF line 2150 pins 1 = NTSC M, 16 = PAL B). 0 is accepted and means the same as 1, for passes run before the numbering was corrected. The three NTSC bits are in the vendor's 60 Hz group and need no bring-up change: the difference is slave 0x88 reg 0x1C (0, 0, 3) and reg 0x0C bit 4 (set, clear, set) - notes/762, certified on hardware in notes/763. Everything else is a FRONT-END EXPERIMENT: the vendor gives the five PAL letters the SAME writes (0x1C = 1, bit 4 clear), so they are indistinguishable at the chip by design, and PAL-M/PAL-N/PAL-60/SECAM differ only in the 0x1C code (4, 5, 2, 2) - notes/767. The VI keeps the certified 240-line NTSC field for all of them, so a 50 Hz source fills part of the frame only. Applied on every STREAMON and on VIDIOC_S_STD, whichever comes first; the full list is also reachable live with VIDIOC_S_STD / v4l2-ctl --set-std.");

static const char *m1_std_name(v4l2_std_id s)
{
	switch (s) {
	case V4L2_STD_NTSC_M:	return "NTSC-M";
	case V4L2_STD_NTSC_M_JP:	return "NTSC-M-J";
	case V4L2_STD_NTSC_443:	return "NTSC-4.43";
	case V4L2_STD_PAL_B:	return "PAL-B";
	case V4L2_STD_PAL_D:	return "PAL-D";
	case V4L2_STD_PAL_G:	return "PAL-G";
	case V4L2_STD_PAL_H:	return "PAL-H";
	case V4L2_STD_PAL_I:	return "PAL-I";
	case V4L2_STD_PAL_M:	return "PAL-M";
	case V4L2_STD_PAL_N:	return "PAL-N";
	case V4L2_STD_PAL_Nc:	return "PAL-Nc";
	case V4L2_STD_PAL_60:	return "PAL-60";
	case V4L2_STD_SECAM_B:	return "SECAM-B";
	case V4L2_STD_SECAM_D:	return "SECAM-D";
	case V4L2_STD_SECAM_G:	return "SECAM-G";
	case V4L2_STD_SECAM_H:	return "SECAM-H";
	case V4L2_STD_SECAM_K:	return "SECAM-K";
	case V4L2_STD_SECAM_K1:	return "SECAM-K1";
	case V4L2_STD_SECAM_L:	return "SECAM-L";
	case V4L2_STD_SECAM_LC:	return "SECAM-Lc";
	default:		return "unknown";
	}
}

static bool m1_std_code(v4l2_std_id s, int *code, bool *bit4, bool *is50)
{
	switch (s) {
	case V4L2_STD_NTSC_M:	*code = 0; *bit4 = true;  *is50 = false; return true;
	case V4L2_STD_NTSC_M_JP:	*code = 0; *bit4 = false; *is50 = false; return true;
	case V4L2_STD_NTSC_443:	*code = 3; *bit4 = true;  *is50 = false; return true;
	case V4L2_STD_PAL_B:
	case V4L2_STD_PAL_D:
	case V4L2_STD_PAL_G:
	case V4L2_STD_PAL_H:
	case V4L2_STD_PAL_I:	*code = 1; *bit4 = false; *is50 = true;  return true;
	case V4L2_STD_PAL_M:	*code = 4; *bit4 = true;  *is50 = false; return true;
	case V4L2_STD_PAL_N:
	case V4L2_STD_PAL_Nc:	*code = 5; *bit4 = true;  *is50 = true;  return true;
	case V4L2_STD_PAL_60:	*code = 2; *bit4 = false; *is50 = false; return true;
	case V4L2_STD_SECAM_B:
	case V4L2_STD_SECAM_D:
	case V4L2_STD_SECAM_G:
	case V4L2_STD_SECAM_H:
	case V4L2_STD_SECAM_K:
	case V4L2_STD_SECAM_K1:
	case V4L2_STD_SECAM_L:
	case V4L2_STD_SECAM_LC:	*code = 2; *bit4 = false; *is50 = true;  return true;
	default:		return false;
	}
}

static void m1_std_apply(const char *where)
{
	int code = 0;
	bool set_bit4 = true, is50 = false;
	u8 c0c = 0xee, ask, back1c = 0xee, back0c = 0xee;

	if (!m1_std_code(m1_std, &code, &set_bit4, &is50)) {
		pci_warn(pdev_own, "m1 std: %s - no vendor standard code for 0x%016llx, front end left alone\n",
			 where, (unsigned long long)m1_std);
		return;
	}
	bool have0c = false, w1c = false, w0c = false;
	int busy = 100;

	i2c_recover();
	tw(0x0cfe8, 0x00001fffu);
	while (rd(0x0c008) & 0x880u) {
		msleep(1);
		if (--busy == 0)
			break;
	}

	if (fe_read(0x88, 0x0c, &c0c) == 0)
		have0c = true;
	ask = have0c ? (u8)((c0c & 0xefu) | (set_bit4 ? 0x10u : 0u)) : (u8)(set_bit4 ? 0x10u : 0u);

	w1c = fe_write(0x88, 0x1c, (u8)code);
	msleep(10);
	w0c = fe_write(0x88, 0x0c, ask);
	msleep(10);

	if (is50) {
		u8 r7 = 0xee, r55 = 0xee, was7, was55;
		static const u8 abs_[5] = { 0x08, 0x09, 0x0b, 0x0d, 0x0e };
		static const u8 abs_v[5] = { 0x19, 0x20, 0xd2, 0x00, 0x11 };
		size_t gi;
		int bad = 0;

		if (fe_read(0x88, 0x07, &r7) == 0) {
			was7 = r7;
			bad += !fe_write(0x88, 0x07, (u8)((r7 & 0x0fu) | 0x10u));
		} else {
			was7 = 0xee;
			bad++;
		}
		msleep(10);
		if (fe_read(0x88, 0x55, &r55) == 0) {
			was55 = r55;
			bad += !fe_write(0x88, 0x55, (u8)(r55 & 0xefu));
		} else {
			was55 = 0xee;
			bad++;
		}
		msleep(10);
		for (gi = 0; gi < ARRAY_SIZE(abs_); gi++) {
			bad += !fe_write(0x88, abs_[gi], abs_v[gi]);
			msleep(10);
		}
		(void)fe_read(0x88, 0x07, &r7);
		(void)fe_read(0x88, 0x55, &r55);
		pci_info(pdev_own, "m1 std: %s - 50 Hz group block on slave 0x88: reg 0x07 (was %02x, wrote low-nibble|0x10) reads %02x, reg 0x55 (was %02x, cleared bit 4) reads %02x, plus 0x08=19 0x09=20 0x0b=d2 0x0d=00 0x0e=11; %d transfer(s) did not complete (vendor 46397-46421)\n",
			 where, was7, r7, was55, r55, bad);
	}

	{
		u8 r01 = 0xee;

		if (fe_read(0x88, 0x01, &r01) == 0) {
			u8 cls = (u8)(r01 & 0xc9u);

			pci_info(pdev_own, "m1 std: %s - slave 0x88 reg 0x01 = %02x, (reg & 0xc9) = %02x: the vendor calls that %s for the %s group%s\n",
				 where, r01, cls,
				 cls == 0x48 ? "60 Hz LOCKED" : (cls == 0x49 ? "50 Hz LOCKED" : "neither lock class"),
				 is50 ? "50 Hz" : "60 Hz",
				 (is50 && cls == 0x48) ? " - LOCKED TO THE WRONG GROUP" :
				 (!is50 && cls == 0x49) ? " - LOCKED TO THE WRONG GROUP" : "");
		} else {
			pci_info(pdev_own, "m1 std: %s - slave 0x88 reg 0x01 did not answer, so the vendor's lock test could not run\n",
				 where);
		}
	}
	(void)fe_read(0x88, 0x1c, &back1c);
	(void)fe_read(0x88, 0x0c, &back0c);
	pci_info(pdev_own, "m1 std: %s - %s on slave 0x88: reg 0x1C asked %02x read back %02x (%s), reg 0x0C bit4 %s (asked %02x from %s, read back %02x, %s) [%s]\n",
		 where, m1_std_name(m1_std), code, back1c, w1c ? "written" : "NOT written",
		 set_bit4 ? "SET" : "CLEAR", ask,
		 have0c ? "live read" : "no read - blind write", back0c,
		 w0c ? "written" : "NOT written",
		 is50 ? "vendor FUN_0005ce00 46235/46302, 50 Hz group"
		      : "vendor FUN_0005ce00 46217-46348, 60 Hz group; geometry untouched");
}

#define M1_IN_COMPOSITE		0
#define M1_IN_SVIDEO		1
#define M1_IN_COMPONENT		2
#define M1_IN_DVI		3

static int dvi_level = 1;
module_param(dvi_level, int, 0444);
MODULE_PARM_DESC(dvi_level, "Which mst_dvi level the DVI-D input runs when VIDIOC_S_INPUT selects it. Default 1 = the vendor's full input-0/1 bring-up, page 0 reg 0x51 = 0x81. 19 = the same bring-up with 0x51 = 0x88, the community MST3367 driver's `dvi mode?` value (notes/804), which our vendor export never writes. 20 = level 1 plus the chip's OUTPUT stage that no vendor-sourced pass has ever written - page 0 0xB0 = 0x20 (hdcapm: YUV422 / 8-bit / EXTERNAL SYNC, overwriting the certified 0x14), the 0xAB/0xAC/0x90/0x91 colour-range cells, the CSC matrix at 0x92, and 0xE2 = 0 (notes/804 s3, notes/805 s4). Levels 14-18 are the COMPONENT (input 2) configuration and are not what this input should run.");

static int dvi_input;
module_param(dvi_input, int, 0444);
MODULE_PARM_DESC(dvi_input, "1 = publish a V4L2 input, index 3 = DVI-D, selectable with VIDIOC_S_INPUT. Default 0 = the analog inputs only. Selecting it runs the vendor's input-0/1 branch of FUN_00030ba0 (mst_dvi level 1: the full digital bring-up with slave 0x9c page 0 reg 0x51 = 0x81, the FPGA MST reset pulse, the route and GPIO tail, FUN_000163f0 and the auto-phase search), then re-asserts the digital route (slave 0x98 regs 0x20 = 0, 0x24 = 1, 0x25 = 1) and reads the ADC detector. The analog audio mux pair is deliberately not touched - notes/715 decoded it for the analog inputs, and a TMDS source carries its audio in the link. Refused while the queue is busy or streaming, because the sequence runs seconds of delays inside the ioctl. Geometry is untouched, so a DVI source arrives in whatever window the current mode declares (notes/803).");

static int comp_input;
module_param(comp_input, int, 0444);
MODULE_PARM_DESC(comp_input, "1 = publish a third V4L2 input, index 2 = Component, and let VIDIOC_S_INPUT select it. Default 0 = two inputs, as certified. Selecting it runs the vendor's input-2 write set (mst_dvi level 14: slave 0x9c pages 0/1/2 with page 0 reg 0x51 = 0x21, the FPGA MST reset pulse and route pair, slave 0x98 regs 0x20 = 0 / 0x24 = 1 / 0x25 = 1, FUN_000163f0 and the auto-phase search) plus the audio-mux pair notes/715 decodes for inputs 2/3/5/6 (0xe004 bit 5 clear, bit 3 set). It is refused while the queue is busy or streaming: the sequence runs seconds of msleep inside the ioctl and has never been executed under a live ring. Geometry is untouched, so a 480i/576i/720p component source arrives in whatever window the current mode declares (notes/795). UNTESTED ON HARDWARE: no component source has ever been connected on this bench.");

static void m1_comp_route(const char *where)
{
	bool ok = true;

	ok &= fe_write(0x98, 0x20, 0x00);
	ok &= fe_write(0x98, 0x24, 0x01);
	ok &= fe_write(0x98, 0x25, 0x01);
	gpio_rmw("component audio mux, notes/715 (inputs 2/3/5/6: clear bit 5, set bit 3)", ~0x20u, 0x08u);
	pci_info(pdev_own, "m1 input: %s - Component route re-asserted (slave 0x98 reg 0x20 = 0, 0x24 = 1, 0x25 = 1, %s); the analog decoder is NOT re-selected, so slave 0x88 keeps whatever the last composite/S-Video pass left there\n",
		 where, ok ? "all three written" : "ONE OR MORE NOT WRITTEN");
}

static void m1_component_apply(const char *where)
{
	pci_info(pdev_own, "m1 input: %s - Component selected: the vendor's crossbar input 2 runs FUN_00030ba0 (the digital bring-up), not the analog crossbar writes of inputs 5/6; replaying it as mst_dvi level 14 with page 0 reg 0x51 = 0x21\n",
		 where);
	mst9c_dvi_bringup(14);
	gpio_rmw("component audio mux, notes/715 (inputs 2/3/5/6: clear bit 5, set bit 3)", ~0x20u, 0x08u);
	mst9c_adc_detect();
}

static int route_verify;
module_param(route_verify, int, 0444);
MODULE_PARM_DESC(route_verify, "1 = read back the datapath route cells (slave 0x98 regs 0x20/0x21/0x24/0x25 and FPGA cell 0xe004) and print them, plus the delta from the first reading in this load. Default 0 = never read. Read-only: it writes nothing, and it is the check that distinguishes 'the digital route was selected' from 'the I2C transfer for selecting it completed' - fe_write proves only the latter (notes/811).");

static void m1_route_verify(const char *where)
{
	static bool have_base;
	static u8 base[4];
	static u32 base_gpio;
	static const u8 reg[4] = { 0x20, 0x21, 0x24, 0x25 };
	u8 v[4] = { 0xee, 0xee, 0xee, 0xee };
	u32 gpio = rd(0xe004);
	int i, failed = 0;

	if (!route_verify)
		return;

	for (i = 0; i < 4; i++) {
		i2c_recover();
		if (fe_read(0x98, reg[i], &v[i]))
			continue;
		failed++;
		v[i] = 0xee;
	}

	if (!have_base) {
		memcpy(base, v, sizeof(base));
		base_gpio = gpio;
		have_base = true;
		pci_info(pdev_own, "m1 route: %s - baseline route cells: slave 0x98 reg 0x20 = %02x, 0x21 = %02x, 0x24 = %02x, 0x25 = %02x; FPGA 0xe004 = %08x (bit 17 %s). %d read(s) failed (0xee = unread)%s\n",
			 where, v[0], v[1], v[2], v[3], gpio, (gpio & 0x20000u) ? "set" : "clear",
			 failed, failed ? " - a NACK on this slave poisons the rest of the load (notes/740)" : "");
		return;
	}

	{
		char delta[128];
		int n = 0;

		for (i = 0; i < 4; i++)
			if (v[i] != base[i])
				n += scnprintf(delta + n, sizeof(delta) - n, " 0x%02x:%02x->%02x",
					 reg[i], base[i], v[i]);
		if (gpio != base_gpio)
			n += scnprintf(delta + n, sizeof(delta) - n, " 0xe004:%08x->%08x", base_gpio, gpio);
		if (!n)
			scnprintf(delta, sizeof(delta), "  (no cell changed since the baseline)");

		pci_info(pdev_own, "m1 route: %s - now: 0x98 0x20 = %02x, 0x21 = %02x, 0x24 = %02x, 0x25 = %02x; 0xe004 = %08x.%s  The certified digital selection asks 0x20 = 00, 0x24 = 01, 0x25 = 01; the analog route leaves 0x20 = 01 (fetable), so a 0x20 reading of 01 after a DVI-D select means the route never latched and every digital conclusion in notes/805-811 is about a card that stayed on the analog path%s\n",
			 where, v[0], v[1], v[2], v[3], gpio, delta,
			 failed ? " (with unread cells, so treat as unknown rather than as a reading)" : "");
	}
}

static int dvi_5d0c = -1;
module_param(dvi_5d0c, int, 0444);
MODULE_PARM_DESC(dvi_5d0c, "Which vendor branch of the 0xe004 read-modify-write to apply when VIDIOC_S_INPUT selects DVI-D. Default -1 = do nothing: notes/816 established from the vendor export that our certified ladder IS the 0x5d0c==1 branch, and that branch's 0xe004 state (bit 5 clear, bit 3 set) is already the state on this card at bind (0002c048), so there is nothing to write - and dvi_5d0c=0 was measured to move the cell AWAY from it. 0 = the 0x5d0c==0 branch (set bit 5), 1 = the 0x5d0c==1 branch, kept for deliberate comparison. The vendor writes this cell for every input and we have never written it for the digital ones; route_verify can read the cell back, so the effect is measurable (notes/813, notes/814).");

static void m1_dvi_route(const char *where)
{
	bool ok = true;

	ok &= fe_write(0x98, 0x20, 0x00);
	ok &= fe_write(0x98, 0x24, 0x01);
	ok &= fe_write(0x98, 0x25, 0x01);
	switch (dvi_5d0c) {
	case 0:
		gpio_rmw("DVI-D, vendor 0x5d0c==0 branch (pseudo 50122): set bit 5", 0xffffffffu, 0x20u);
		break;
	case 1:
		gpio_rmw("DVI-D, vendor 0x5d0c==1 branch (pseudo 50125): clear bit 5, set bit 3", ~0x20u, 0x08u);
		break;
	default:
		pci_info(pdev_own, "m1 input: %s - 0xe004 left untouched (dvi_5d0c=%d), the pre-notes/814 behaviour kept for comparison\n",
			 where, dvi_5d0c);
		break;
	}
	pci_info(pdev_own, "m1 input: %s - DVI-D route re-asserted (slave 0x98 reg 0x20 = 0, 0x24 = 1, 0x25 = 1, %s; 0xe004 branch %d). 'written' for the 0x98 cells means only that the I2C transfer completed - route_verify=1 reads them back, and 0xe004 is an FPGA cell this driver can read directly (notes/811, notes/814)\n",
		 where, ok ? "all three written" : "ONE OR MORE NOT WRITTEN", dvi_5d0c);
	m1_route_verify(where);
}

static void mst9c_link_read(const char *where)
{
	u8 v = 0xee, f14 = 0xee, f15 = 0xee, sel = 0xee;
	int tries, got = 0;

	for (tries = 0; tries < 3 && !got; tries++) {
		i2c_recover();
		got = mst9c_read(0x0055, &v);
	}
	if (!got) {
		pci_warn(pdev_own, "m1 input: %s - the link cell (page 0 reg 0x55) could not be read in 3 attempts. No pass in this campaign has ever read this cell successfully, so treat that as an open question about the cell, not as a reading of zero\n",
			 where);
		return;
	}
	(void)mst9c_read(0x0014, &f14);
	(void)mst9c_read(0x0015, &f15);
	(void)mst9c_read(0x0051, &sel);
	pci_info(pdev_own, "m1 input: %s - page 0 reg 0x55 = %02x, & 0x3c = %02x -> %s on the community driver's own test (hdcapm MST3367_HDMI_MODE_DETECT gates its whole timing read on this bit; notes/804). Context: 0x14 = %02x, 0x15 = %02x (the vendor's own signal-class flags), 0x51 = %02x (the input selector we wrote)\n",
		 where, v, v & 0x3c, (v & 0x3c) ? "LINK/LOCK" : "no lock, no TMDS timing to read",
		 f14, f15, sel);
}

static void m1_dvi_apply(const char *where)
{

	pci_info(pdev_own, "m1 input: %s - DVI-D selected: running the vendor's input-0/1 branch of FUN_00030ba0 as mst_dvi level %d, with page 0 reg 0x51 = %s. Geometry is untouched, so the source's own mode arrives in whatever window the current mode declares\n",
		 where, dvi_level,
		 dvi_level == 19 ? "0x88 (hdcapm's DVI value, notes/804)" :
		 dvi_level == 20 ? "0x81 plus the output stage (notes/808)" : "0x81 (input-0/1, pseudo 17223-17335)");
	mst9c_dvi_bringup(dvi_level);
	m1_dvi_route(where);
	mst9c_link_read(where);
	mst9c_adc_detect();
}

static unsigned int m1_input_max(void)
{
	unsigned int m = M1_IN_SVIDEO;

	if (comp_input)
		m = M1_IN_COMPONENT;
	if (dvi_input)
		m = M1_IN_DVI;
	return m;
}

static void m1_input_apply(const char *where)
{

	m1_route_verify(where);
	u32 ask = m1_input == M1_IN_SVIDEO ? 0x54u : 0x40u;
	u8 back = 0xee;
	bool wrote = false;
	int busy = 100;
	int ret;

	if (m1_input == M1_IN_COMPONENT) {
		m1_comp_route(where);
		return;
	}
	if (m1_input == M1_IN_DVI) {
		m1_dvi_route(where);
		return;
	}

	i2c_recover();
	tw(0x0cfe8, 0x00001fffu);

	while (rd(0x0c008) & 0x880u) {
		msleep(1);
		if (--busy == 0)
			goto read_back;
	}
	wrote = fe_write(0x88, 0x02, (u8)ask);
read_back:
	ret = fe_read(0x88, 0x02, &back);
	(void)ret;
	pci_info(pdev_own, "m1 input: %s - %s (slave 0x88 reg 0x02 asked %02x, read back %02x, %s)\n",
		 m1_input == M1_IN_SVIDEO ? "S-Video" : "Composite", where, ask, back,
		 wrote ? "written" : "NOT written");
}

static int m1_s_input(struct file *file, void *fh, unsigned int i)
{
	m1_note_call("VIDIOC_S_INPUT");
	(void)file; (void)fh;
	if (i > m1_input_max())
		return -EINVAL;
	if ((i == M1_IN_COMPONENT || i == M1_IN_DVI) &&
	    (vb2_is_busy(&m1_q) || READ_ONCE(m1_streaming))) {
		pci_info(pdev_own, "m1 input: VIDIOC_S_INPUT %s refused - the bring-up sequence runs seconds of delays and has never been executed with a live ring (same rule as the geometry refusal in notes/794, and notes/801's certified result covers VIDIOC_S_FMT, not this)\n",
			 i == M1_IN_DVI ? "DVI-D" : "Component");
		return -EBUSY;
	}
	m1_input = (u8)i;
	if (i == M1_IN_COMPONENT)
		m1_component_apply("VIDIOC_S_INPUT");
	else if (i == M1_IN_DVI)
		m1_dvi_apply("VIDIOC_S_INPUT");
	else
		m1_input_apply("VIDIOC_S_INPUT");
	return 0;
}

static int i2cheal;
module_param(i2cheal, int, 0444);
MODULE_PARM_DESC(i2cheal, "1 = when the 0x84 probe proves the I2C engine has been poisoned, run the vendor's engine bring-up and stuck-engine cure immediately (saa7160_i2c_heal, P:50505-50577) and re-read the control register that failed. Default 0 = report only, as before.");

static int eeprom_map = 1;
module_param(eeprom_map, int, 0444);
MODULE_PARM_DESC(eeprom_map, "1 (default) = after the front-end read-back, read the on-card EEPROM at slave 0xa0 (16-bit internal address): the saa716x_romhdr header at 0x0000 and the 16 identity bytes at 0x0002 that the vendor's identity property reads. Both I2C engines are tried, the front-end engine at 0xc000 first and then the one at 0xb000. Followed by the I2C engine heal. 0 = leave the EEPROM alone (notes/60, notes/743).");

struct i2c_engine {
	u16 word, status, recover, err, errclr;
	const char *name;
};

static const struct i2c_engine eng_fe  = { 0xc000, 0xc008, 0xc00c, 0xcfe0, 0xcfe8, "channel 1 (0xc000, the front-end bus)" };
static const struct i2c_engine eng_alt = { 0xb000, 0xb008, 0xb00c, 0xbfe0, 0xbfe8, "channel 0 (0xb000, where the vendor reads the EEPROM)" };

static bool ee_wait_idle(const struct i2c_engine *e)
{
	int i;

	for (i = 0; i < 100; i++) {
		if (!(rd(e->status) & 0x880))
			return true;
		msleep(1);
	}
	return false;
}

static bool ee_push(const struct i2c_engine *e, u32 word, bool errchk)
{
	int t;
	u32 st = 0;

	for (t = 0; t < 1000; t++) {
		st = rd(e->status);
		if (st == 0xffffffffu)
			return false;
		if (!(st & 0x880))
			break;
	}
	if (st & 0x880)
		return false;
	tw(e->word, word);
	for (t = 0; t < 5000; t++) {
		st = rd(e->status);
		if (st == 0xffffffffu)
			return false;
		if (st & 0x40)
			break;
	}
	if (!(st & 0x40))
		return false;
	if (!errchk)
		return true;
	for (t = 0; t < 1000; t++) {
		st = rd(e->err);
		if (st & 199)
			break;
	}
	tw(e->errclr, st);
	return !(st & 0x46);
}

static bool ee_read_seq(const struct i2c_engine *e, u8 sla, u16 off, u8 *out, size_t n,
			const char **step)
{
	size_t i;
	int t;
	u32 v;

	tw(e->errclr, 0x1fff);
	if (!ee_wait_idle(e)) {
		*step = "engine not idle";
		return false;
	}
	if (!ee_push(e, (u32)sla | 0x100, true) ||
	    !ee_push(e, (u32)(u8)(off >> 8), false) ||
	    !ee_push(e, (u32)(u8)(off & 0xff) | 0x200, false)) {
		*step = "address write";
		return false;
	}
	for (i = 0; i < n; i++) {
		tw(e->errclr, 0x1fff);
		if (!ee_wait_idle(e)) {
			*step = "engine not idle between read tokens";
			return false;
		}
		if (!ee_push(e, (u32)sla | 0x101, i == 0) || !ee_push(e, 0x200, false)) {
			*step = "read token";
			return false;
		}
		for (t = 0; t < 5000; t++) {
			v = rd(e->status);
			if (v == 0xffffffffu) {
				*step = "status reads all ones";
				return false;
			}
			if ((v & 0x410) == 0)
				break;
		}
		if (v & 0x410) {
			*step = "read never completed";
			return false;
		}
		out[i] = (u8)rd(e->word);
	}
	return true;
}

#define EE_SPAN 384u
#define EE_CHUNK 48u

static void eeprom_dump(void)
{
	static const struct i2c_engine *const engines[] = { &eng_fe, &eng_alt };
	static const size_t want = EE_SPAN;
	static const size_t chunk = EE_CHUNK;
	u8 b[EE_SPAN];
	char line[16 * 3 + 1], ascii[17];
	size_t got = 0, i, k, off;
	const char *step = NULL;
	const struct i2c_engine *win = NULL;

	if (!eeprom_map)
		return;
	for (k = 0; k < ARRAY_SIZE(engines) && !win; k++) {
		const struct i2c_engine *e = engines[k];

		got = 0;
		step = NULL;
		for (off = 0; off < want; off += chunk) {
			size_t n = min_t(size_t, chunk, want - off);

			if (!ee_read_seq(e, 0xa0, (u16)off, &b[off], n, &step))
				break;
			got = off + n;
		}
		pci_info(pdev_own, "eeprom: %s: slave 0xa0 gave %zu of %zu byte(s)%s%s\n",
			 e->name, got, want, got ? "" : ", stopping at ",
			 got ? "" : (step ? step : "no failure named"));
		if (got)
			win = e;
	}
	if (!win)
		goto heal;
	for (i = 0; i < got; i += 16) {
		size_t j, n = min_t(size_t, 16, got - i);

		line[0] = ascii[0] = '\0';
		for (j = 0; j < n; j++) {
			snprintf(line + j * 3, 4, "%02x ", b[i + j]);
			ascii[j] = (b[i + j] >= 0x20 && b[i + j] < 0x7f) ? (char)b[i + j] : '.';
		}
		ascii[n] = '\0';
		pci_info(pdev_own, "eeprom 0x%04x: %s| ascii %s\n", (unsigned)i, line, ascii);
	}

	for (i = 0; i + 3 < got; i++)
		if (b[i] == 0x17 && b[i + 1] == 0x75 && b[i + 2] == 0xab && b[i + 3] == 0x12)
			pci_info(pdev_own, "eeprom: subsystem pair 7517:12ab found at offset 0x%04x, as four LE bytes\n",
				 (unsigned)i);

	{
		size_t start = 0;
		bool found = false;

		for (i = 0; i + 5 <= got && i < 256; i++)
			if (b[i] == 'S' && b[i + 1] == 'T' && b[i + 2] == 'A' &&
			    b[i + 3] == 'R' && b[i + 4] == 'T') {
				start = i;
				found = true;
				break;
			}
		if (!found) {
			pci_info(pdev_own, "eeprom: no 'START' descriptor in the first %zu bytes, so this is not the ROM format the open-source driver parses\n",
				 got);
			goto heal;
		}
		i = start + 5;
		if (i + 8 > got)
			goto heal;
		{
			u16 hdr = (u16)(b[i] | (b[i + 1] << 8));
			u16 dsize = (u16)(b[i + 4] | (b[i + 5] << 8));
			u8 ndev = b[i + 6];

			pci_info(pdev_own, "eeprom: 'START' at 0x%04x, then the open-source romhdr - header_size %u (must be 8), compression %u, version %u, data_size %u, devices %u, checksum %02x\n",
				 (unsigned)start, hdr, b[i + 2], b[i + 3], dsize, ndev, b[i + 7]);
			if (hdr != 8)
				goto heal;
			i += 8;

			{
				unsigned int n;

				for (n = 0; n < ndev && n < 8 && i + 16 <= got; n++) {
					const u8 *d = &b[i];
					u32 dtype = (u32)d[4] | ((u32)d[5] << 8) |
						      ((u32)d[6] << 16) | ((u32)d[7] << 24);
					u16 ssize = d[0];
					u16 ext = (u16)(d[14] | (d[15] << 8));
					size_t pos = 0;
					size_t e;

					line[0] = '\0';
					for (e = 0; e < ext && i + 16 + (size_t)(d[12] | (d[13] << 8)) + e < got &&
							pos + 3 <= sizeof(line); e++)
						pos += scnprintf(line + pos, sizeof(line) - pos, "%02x ",
							 b[i + 16 + (size_t)(d[12] | (d[13] << 8)) + e]);
					u16 asize = (u16)(d[12] | (d[13] << 8));
					unsigned busaddr = asize ? (d[16] >> 1) : 0;

					pci_info(pdev_own, "eeprom: device %u - struct_size %u (the mirror's devinfo is 16), device_id %u, master_devid %u, master_busid %u, device_type %08x%s%s%s%s%s, implem_id %04x, path_id %u, gpio_id %u, addr_size %u, extd_data_size %u\n",
						 n, ssize, d[1], d[2], d[3], dtype,
						 (dtype & 0x1) ? " DECODER" : "",
						 (dtype & 0x2) ? " GPIO_SOURCE" : "",
						 (dtype & 0x4) ? " VIDEO_DECODER" : "",
						 (dtype & 0x8) ? " AUDIO_DECODER" : "",
						 (dtype & 0x10) ? " EVENT_SOURCE" : "",
						 (unsigned)(d[8] | (d[9] << 8)), d[10], d[11],
						 asize, ext);
					if (asize)
						pci_info(pdev_own, "eeprom:   it lives at I2C address %02x in the 7-bit form, %02x in the 8-bit form the engine takes (the mirror shifts the byte right by one)\n",
							 busaddr, (unsigned)(d[16]));
					if (ext)
						pci_info(pdev_own, "eeprom:   its extended data: %s\n", line);
					if (ssize < 16)
						break;

					i += ssize + asize + ext;
				}
			}
		}
	}
heal:
	if (i2cheal) {
		int rc = core_ctx ? saa7160_i2c_heal(core_ctx) : -ENODEV;

		pci_info(pdev_own, "eeprom: engine heal after the EEPROM read (rc %d), because a NACK poisons this engine; 0xc008 = %08x 0xb008 = %08x\n",
			 rc, rd(0xc008), rd(0xb008));
	}
}

static int mismatch_ok;
module_param(mismatch_ok, int, 0444);
MODULE_PARM_DESC(mismatch_ok, "1 = allow VIDIOC_STREAMON on the 625-line window while the front end is a 60 Hz standard, which notes/786 shows is the pairing that hung the host twice: the VI writes part of a frame and then reports a window break on every completion (m1p-220956 measured 261 lines and 68/68 breaks). Default 0 refuses with -EINVAL so an application cannot walk into it. The opposite mismatch - a 50 Hz front end under the 525-line window - is allowed unconditionally, because notes/764-767 ran that successfully as a cropped PAL picture.");

static int signal_probe;
module_param(signal_probe, int, 0444);
MODULE_PARM_DESC(signal_probe, "1 = at STREAMON, ask slave 0x84 for note 730's one-register signal decode (reg 0x10 = presence, 50/60 Hz and active lines; reg 0x12 = copy protection), and print what it decoded. Default 0 and it should stay 0: note 740 proved 0x84 is NOT on this bus, and a NACK against an absent slave leaves the I2C engine unable to complete anything for the rest of the load - reads AND writes. The 'POISON CONFIRMED' line in pass m1p-145726 came from this probe. Use it only on a load you intend to end afterwards.");

static int m1_start_streaming(struct vb2_queue *q, unsigned int count)
{
	m1_note_call("VIDIOC_STREAMON");

	{
		int code = 0;
		bool bit4 = false, is50 = false;

		m1_std_code(m1_std, &code, &bit4, &is50);
		if (m1_mode->rate_den == 1000 && !is50 && !mismatch_ok) {
			pci_warn(pdev_own, "m1 cap: STREAMON refused - the VI window is %ux%u (625-line geometry) while the front end is %s (50 Hz? %s). This is notes/733's mismatch in the direction that hung the host twice: the VI writes part of a frame and then reports a window break on every completion. Either set a matching standard (VIDIOC_S_STD, or -standard pal-b) or select a 525-line window\n",
				 m1_mode->w, m1_mode->h, m1_std ? m1_std_name(m1_std) : "(unset)",
				 is50 ? "yes" : "no");
			return -EINVAL;
		}
	}
	(void)q; (void)count;
	if (!mmu_pte_ok) {
		pci_err(pdev_own, "m1 cap: STREAMON refused, the MMU never confirmed it translates our page tables\n");
		return -EIO;
	}
	m1_seq = m1_done = m1_empty = m1_fid0 = m1_fid1 = m1_short = m1_skip = 0;
	m1_runs++;
	mark_parse();
	atomic_set(&serv_runs, 0);
	atomic_set(&serv_breaks, 0);
	m1_counts("before STREAMON");

	m1_ring_arm("at STREAMON");
	WRITE_ONCE(m1_streaming, true);
	m1_input_apply("VIDIOC_STREAMON");

	m1_std_apply("VIDIOC_STREAMON");

	if (!signal_probe) {
		pci_info(pdev_own, "m1 signal: the 0x84 decode is skipped - that slave is absent and asking it poisons the engine for the rest of this load (notes/740); signal_probe=1 to ask it anyway\n");
	} else {
		u8 ctl_before = 0xee, reg10 = 0xee, reg12 = 0xee, ctl_after = 0xee;
		bool ok_ctl_before, ok_10, ok_12, ok_ctl_after;
		int r_ctl_before, r_10, r_12, r_ctl_after;

		r_ctl_before = fe_read(0x88, 0x02, &ctl_before);
		ok_ctl_before = r_ctl_before == 0;
		r_10 = fe_read(0x84, 0x10, &reg10);
		ok_10 = r_10 == 0;
		r_12 = fe_read(0x84, 0x12, &reg12);
		ok_12 = r_12 == 0;
		r_ctl_after = fe_read(0x88, 0x02, &ctl_after);
		ok_ctl_after = r_ctl_after == 0;
		pci_info(pdev_own,
			 "m1 signal: control 0x88:0x02 BEFORE 0x84 = %02x (ok %d); 0x84:0x10 = %02x (ok %d), 0x84:0x12 = %02x (ok %d); control AFTER = %02x (ok %d). %s\n",
			 ctl_before, ok_ctl_before, reg10, ok_10, reg12, ok_12, ctl_after, ok_ctl_after,
			 (!r_ctl_before && r_ctl_after) ? "POISON CONFIRMED: the bus worked before the 0x84 attempts and not after them"
				      : r_ctl_before ? "the control failed even before 0x84 was touched - the read path itself is the problem"
						    : "both controls fine - 0x84 answered badly but nothing was poisoned");
		if (i2cheal && !r_ctl_before && r_ctl_after) {
			int rc = saa7160_i2c_heal(core_ctx);
			u8 retry;
			int r2 = fe_read(0x88, 0x02, &retry);

			pci_info(pdev_own, "m1 heal: the vendor engine bring-up ran (rc %d); control 0x88:0x02 now reads %02x (ok %d) - %s. Engine status cells: 0xc008 = %08x, 0xb008 = %08x.\n",
				 rc, retry, r2 == 0, r2 ? "the bus is still dead" : "the bus answers again",
				 rd(0xc008), rd(0xb008));
		}
		if (!r_10 && !r_12 && reg10 != 0xee)
			pci_info(pdev_own, "m1 signal: decoded - %s, %s, %u lines/field, %s\n",
				 (reg10 & 0x03) == 0x01 ? "signal present" : "NO LOCK",
				 (reg10 & 0x43) == 0x41 ? "50 Hz" : "60 Hz",
				 (reg10 & 0x43) == 0x41 ? 288u : 240u,
				 (reg12 & 0x0f) == 0x0c ? "copy protection reported" : "no copy protection");
	}
	pci_info(pdev_own, "m1 cap: STREAMON, %d buffer(s) in the queue, %d bytes each\n",
		 m1_nbufs, m1_img_cur());
	return 0;
}

static void m1_stop_streaming(struct vb2_queue *q)
{
	m1_note_call("VIDIOC_STREAMOFF");
	struct m1_buf *b, *tmp;
	unsigned long flags;

	WRITE_ONCE(m1_streaming, false);
	cancel_work_sync(&m1_cap_work);
	if (m1_arm && !stop_off) {

	} else {
		pci_info(pdev_own, "m1 cap: STREAMOFF quiescing the ring (m1_arm=%d stop_off=%d) - the endpoint stops completing, the re-arm and beat workers are cancelled\n",
			 m1_arm, stop_off);
		WRITE_ONCE(serv_active, false);
		WRITE_ONCE(m1_ring_armed, false);
		cancel_delayed_work_sync(&m1_rearm_work);
		cancel_delayed_work_sync(&m1_beat_work);
		cancel_delayed_work_sync(&m1_watch_work);
	}
	spin_lock_irqsave(&m1_qlock, flags);
	list_for_each_entry_safe(b, tmp, &m1_queued, node) {
		list_del(&b->node);
		vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	spin_unlock_irqrestore(&m1_qlock, flags);
	if (sunit > 0)
		sunit_series("at STREAMOFF - after the full video run, units still armed, quiesce not yet run", 1);
	pci_info(pdev_own, "m1 cap: %lu phase label(s) discarded while no consumer was streaming (notes/697: this is what used to fill the latch queue and be miscounted as an overflow)\n",
		 m1_pdiscard);

	dump_and_verify();
	audio_dump();
	m1_counts("at STREAMOFF");
	pci_info(pdev_own, "m1 cap: STREAMOFF after %lu buffer(s) delivered, %lu completion(s) had no buffer queued, %lu had no vaddr; fid_vid set %lu / clear %lu, %lu gated away by m1_frame=%d; %d completion(s) serviced, %d saw WIN_SEQBRK\n",
		 m1_done, m1_empty, m1_short, m1_fid1, m1_fid0, m1_skip, m1_frame,
		 atomic_read(&serv_runs), atomic_read(&serv_breaks));
}

static const struct vb2_ops m1_qops = {
	.queue_setup		= m1_queue_setup,
	.buf_prepare		= m1_buf_prepare,
	.buf_queue		= m1_buf_queue,
	.start_streaming	= m1_start_streaming,
	.stop_streaming		= m1_stop_streaming,
	.wait_prepare		= vb2_ops_wait_prepare,
	.wait_finish		= vb2_ops_wait_finish,
};

static int m1_fmt_for(struct v4l2_format *f, const struct m1_mode *m)
{
	struct v4l2_pix_format *p = &f->fmt.pix;
	const struct m1_fcc *fc = m1_fcc_find(m1_fcc_sel);

	if (!fc || !(m1_adv_fcc(m->w, m->h) & fc->mask_bit))
		fc = m1_fcc_find(V4L2_PIX_FMT_YUYV);

	p->width = m->w;
	p->height = m->h;
	p->pixelformat = fc->fcc;
	p->field = !m->interlaced ? V4L2_FIELD_NONE :
		 (m1_field ? V4L2_FIELD_ALTERNATE : V4L2_FIELD_INTERLACED_TB);

	p->bytesperline = fc->den == 1 ? (unsigned int)m->w * fc->num : (unsigned int)m->w * 2u;
	p->sizeimage = m1_img_bytes(m, fc);
	p->colorspace = V4L2_COLORSPACE_SMPTE170M;
	p->priv = 0;
	return 0;
}

static int m1_fmt(struct v4l2_format *f)
{
	return m1_fmt_for(f, m1_mode);
}

static int m1_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	(void)file; (void)fh;
	strscpy(cap->driver, DRV_NAME, sizeof(cap->driver));

	if (pdev_own->subsystem_vendor == 0x7517 && pdev_own->subsystem_device == 0x12ab)
		strscpy(cap->card, "PEXHDCAP60L", sizeof(cap->card));
	else
		snprintf(cap->card, sizeof(cap->card), "SAA7160 (%04x:%04x)",
			 pdev_own->subsystem_vendor, pdev_own->subsystem_device);
	scnprintf(cap->bus_info, sizeof(cap->bus_info), "PCI:%s",
		  pci_name(pdev_own));
	return 0;
}

static u8 m1_adv_fcc(unsigned int w, unsigned int h)
{
	const struct m1_adv *a = m1_adv_find(w, h);

	return a ? a->fcc : FCC_YUYV;
}

static int m1_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	size_t i, seen = 0;
	u8 mask = m1_adv_fcc(m1_mode->w, m1_mode->h);

	(void)file; (void)fh;
	if (f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(m1_fccs); i++) {
		if (!(mask & m1_fccs[i].mask_bit))
			continue;
		if (seen++ != f->index)
			continue;
		f->pixelformat = m1_fccs[i].fcc;
		strscpy(f->description, m1_fccs[i].name, sizeof(f->description));
		return 0;
	}
	return -EINVAL;
}

static struct v4l2_ctrl *m1_ctl_mode;

static int m1_mode_index(const struct m1_mode *m);
static int m1_mode_set(u32 idx);
static void m1_mode_pending(const char *when);

static int m1_pending_mode = -1;

static int mode_live = -1;
module_param(mode_live, int, 0444);
MODULE_PARM_DESC(mode_live, "Decides whether the Frame format control may rewrite the VI line-count cells after the ring has run. Default -1 = follow geom_live (currently 1, i.e. allowed while the queue is idle and no buffers are allocated, which notes/798 measured as working). 1 = always allow it, 0 = always refuse it and record the choice as pending. The absolute guard stays in both cases: m1_geom_busy() refuses while a caller holds buffers or the ring is streaming.");

static int m1_pending_from = -1;

static int m1_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{

	m1_note_call("VIDIOC_G_FMT");

	m1_mode_pending("at VIDIOC_G_FMT");
	(void)file; (void)fh;
	return m1_fmt(f);
}

static struct m1_mode m1_synth;

static const struct m1_adv *m1_adv_find(unsigned int w, unsigned int h);

static const struct m1_mode *m1_mode_synth(unsigned int w, unsigned int h)
{
	const struct m1_adv *a = m1_adv_find(w, h);
	unsigned int htotal, field_h;

	if (!a || w * h * 2u > SAA7160_VI_PAGES * 4096u)
		return NULL;
	htotal = a->fam60 ? 858 : 866;
	if (w + 4 >= htotal)
		return NULL;
	field_h = (h == 480 || h == 576) ? h / 2 : h;
	m1_synth = (struct m1_mode){
		.w = (u16)w, .h = (u16)h,
		.interlaced = (h == 480 || h == 576),
		.g140 = (htotal - w - 4) << 16,
		.g144 = ((htotal - w - 4) << 16) | field_h,
		.g304 = (w << 16) | field_h,
		.g300 = (h == 480 || h == 576) ? 0x800020a1u : 0x000020a1u,
		.g100 = 0x00004001u,
		.rate_num = a->fam60 ? 30000 : 25000,
		.rate_den = a->fam60 ? 1001 : 1000,
	};
	return &m1_synth;
}

static const struct m1_mode *m1_mode_pick(unsigned int w, unsigned int h)
{
	const struct m1_mode *m = m1_mode_find(w, h);

	if (m)
		return m;
	return fmt_try ? m1_mode_synth(w, h) : NULL;
}

static void m1_deliver(void *dst, const u8 *src, size_t cap)
{
	size_t want = (size_t)m1_img_cur();
	size_t npix = (size_t)m1_fw * m1_fh;
	u8 *d = dst;
	size_t i;

	if (cap < want) {
		static bool warned;

		if (!warned) {
			warned = true;
			pci_err(pdev_own, "m1 cap: the live frame is %u bytes (%ux%u fourcc %08x) but this buffer only holds %zu - the queue was allocated for another mode. Dropping the frame instead of overrunning kernel memory (notes/788)\n",
				(unsigned int)want, m1_fw, m1_fh, m1_fcc_sel, cap);
		}
		m1_short++;
		return;
	}

	switch (m1_fcc_sel) {
	case V4L2_PIX_FMT_BGR24:
	case V4L2_PIX_FMT_BGR32: {
		bool bgr0 = m1_fcc_sel == V4L2_PIX_FMT_BGR32;
		size_t o = 0;

		for (i = 0; i < npix; i++) {
			int y = src[i * 2], u, v;

			if ((i & 1) == 0) {
				u = src[i * 2 + 1];
				v = src[i * 2 + 3];
			} else {
				u = src[i * 2 - 1];
				v = src[i * 2 + 1];
			}

			y = (y - 16) * 255 / 219; u -= 128; v -= 128;
			d[o++] = (u8)max(0, min(255, y + ((454 * u) >> 8)));
			d[o++] = (u8)max(0, min(255, y - (((88 * u) + (183 * v)) >> 8)));
			d[o++] = (u8)max(0, min(255, y + ((359 * v) >> 8)));
			if (bgr0)
				d[o++] = 0;
		}
		break;
	}
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_YUV420: {
		size_t w = m1_fw, h = m1_fh, plane, px = 0;

		for (plane = 0; plane < h; plane++)
			for (px = 0; px < w; px++)
				d[plane * w + px] = src[(plane * w + px) * 2];
		if (m1_fcc_sel == V4L2_PIX_FMT_NV12) {
			u8 *uv = d + w * h;

			for (plane = 0; plane < h / 2; plane++)
				for (px = 0; px < w / 2; px++) {
					const u8 *row = src + (plane * 2) * w * 2 + px * 4;

					uv[plane * w + px * 2] = row[1];
					uv[plane * w + px * 2 + 1] = row[3];
				}
		} else {
			u8 *u = d + w * h, *v = u + (w / 2) * (h / 2);

			for (plane = 0; plane < h / 2; plane++)
				for (px = 0; px < w / 2; px++) {
					const u8 *row = src + (plane * 2) * w * 2 + px * 4;

					u[plane * (w / 2) + px] = row[1];
					v[plane * (w / 2) + px] = row[3];
				}
		}
		break;
	}
	default:
		memcpy(d, src, PAYLOAD_BYTES);
		break;
	}
}

static int m1_img_cur(void)
{
	const struct m1_fcc *fc = m1_fcc_find(m1_fcc_sel);

	return fc ? (int)m1_img_bytes(m1_mode, fc) : (int)PAYLOAD_BYTES;
}

static int m1_fmt_ok(const struct v4l2_format *f, const char *when)
{
	const struct v4l2_pix_format *p = &f->fmt.pix;
	const struct m1_mode *m;
	const struct m1_fcc *fc;

	if (f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	if (!m1_geom[0].off)
		m1_mode_apply(m1_mode);

	if (m1_pending_mode >= 0) {
		const struct m1_mode *asked = m1_mode_pick(p->width, p->height);

		if (asked && asked == &m1_modes[m1_pending_mode])
			m1_pending_mode = -1;
		else if (!asked || asked == &m1_modes[m1_pending_from])
			m1_mode_pending("at VIDIOC_S_FMT replaying the previous size");
	}
	m = m1_mode_pick(p->width, p->height);
	fc = m1_fcc_find(p->pixelformat);
	if (m && fc && (m1_adv_fcc(m->w, m->h) & fc->mask_bit) &&
	    (unsigned int)m->w * m->h * 2u <= SAA7160_VI_PAGES * 4096u) {
		if (fc->converted)
			pci_info(pdev_own, "m1 fmt: %s - %s is on the vendor's published list for %ux%u but the VI writes YUYV, so this driver converts it in the delivery path. UNTESTED conversion: geometry, cadence and the DMA window are unchanged (the window itself stays packed YUYV); only the bytes handed to the application differ.\n",
				 when, fc->name, m->w, m->h);
		if (!m1_mode_find(p->width, p->height))
			pci_warn(pdev_own, "m1 fmt: %s - %ux%u is on the vendor's published list but has NO geometry words we have seen; fmt_try=1 synthesized them from the vendor's rule (0x0140 = %08x, 0x0144 = %08x, 0x0304 = %08x, 0x0300 = %08x). UNVERIFIED: expect this to be wrong until a pass says otherwise.\n",
				 when, p->width, p->height, m->g140, m->g144, m->g304, m->g300);
		return 0;
	}
	{
		char list[96];
		size_t pos = 0;
		unsigned int q;

		for (q = 0; q < ARRAY_SIZE(m1_modes); q++)
			pos += scnprintf(list + pos, sizeof(list) - pos, "%s%ux%u",
					 q ? ", " : "", m1_modes[q].w, m1_modes[q].h);
		pci_info(pdev_own, "m1 fmt: %s asked for %ux%u fourcc %08x '%c%c%c%c'. This driver PROVES %s (all YUYV, one frame must fit %u bytes of payload window); the card publishes %zu sizes through ENUM_FRAMESIZES and fmt_try=1 will synthesize one of those from the vendor's rule rather than refuse it\n",
			 when, p->width, p->height, p->pixelformat,
			 (char)p->pixelformat, (char)(p->pixelformat >> 8),
			 (char)(p->pixelformat >> 16), (char)(p->pixelformat >> 24),
			 list, SAA7160_VI_PAGES * 4096u, ARRAY_SIZE(m1_advertised));
	}
	return -EINVAL;
}

static int m1_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	m1_note_call("VIDIOC_S_FMT");
	const struct v4l2_pix_format *p = &f->fmt.pix;
	int r;

	(void)file; (void)fh;
	if (vb2_is_busy(&m1_q))
		return -EBUSY;
	r = m1_fmt_ok(f, "VIDIOC_S_FMT");
	if (r)
		return r;
	const struct m1_mode *want = m1_mode_pick(p->width, p->height);
	const bool same = (want == m1_mode);

	if (!same && m1_geom_busy()) {
		const char *why = vb2_is_busy(&m1_q) ?
			"a caller has already allocated buffers of the current size, so the new size would not fit them (notes/788)" :
			READ_ONCE(m1_streaming) ?
			"the ring is streaming" :
			"this endpoint has already delivered buffer(s) since the module was loaded, and reconfiguring its line count after that is the operation that hangs this host instantly (notes/789, 794)";

		pci_warn(pdev_own, "m1 fmt: %ux%u refused - %s (delivered so far %lu, runs %lu). A size change is allowed while the queue is idle and no buffers are allocated; geom_live=0 is the setting that refuses after delivery, and it is off by default since notes/797 (liveswitch-061333 changed geometry after 60 delivered buffers and delivered 60 more, 0 window breaks)\n",
			 p->width, p->height, why, m1_done, m1_runs);
		return -EBUSY;
	}
	r = m1_mode_apply(want);
	if (r)
		return r;
	m1_fcc_sel = p->pixelformat;
	m1_fmt_user = true;
	if (same)
		pci_info(pdev_own, "m1 fmt: %ux%u requested and already the live mode - no geometry written (notes/781: writing the cells for an unchanged mode under an armed ring is what froze the host)\n",
			 p->width, p->height);
	else {
		int code = 0;
		bool bit4 = false, is50 = false;

		m1_geom_quiesce("VIDIOC_S_FMT selecting a different mode");
		m1_geom_issue(m1_geom, "at VIDIOC_S_FMT, endpoint quiesced");

		m1_std_code(m1_std, &code, &bit4, &is50);
		if ((m1_mode->rate_den == 1000) != is50)
			pci_warn(pdev_own, "m1 fmt: the VI window is now %ux%u (%d Hz family) while the front end is %s (%d Hz) - that is the notes/733 mismatch: expect window breaks and no delivered buffers. Set the matching standard as well (VIDIOC_S_STD, or ffmpeg -standard)\n",
				 m1_mode->w, m1_mode->h, m1_mode->rate_den == 1000 ? 50 : 60,
				 m1_std ? m1_std_name(m1_std) : "(unset)", is50 ? 50 : 60);
	}

	if (m1_ctl_mode)
		v4l2_ctrl_s_ctrl(m1_ctl_mode, m1_mode_index(m1_mode));
	return m1_fmt(f);
}

static int m1_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	(void)file; (void)fh;

	if (m1_fmt_ok(f, "VIDIOC_TRY_FMT (reported, not refused: TRY_FMT answers with the mode it would use)"))
		return m1_fmt(f);
	return m1_fmt_for(f, m1_mode_pick(f->fmt.pix.width, f->fmt.pix.height));
}

static const struct m1_adv *m1_adv_find(unsigned int w, unsigned int h)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(m1_advertised); i++)
		if (m1_advertised[i].w == w && m1_advertised[i].h == h)
			return &m1_advertised[i];
	return NULL;
}

static int m1_enum_framesizes(struct file *file, void *fh, struct v4l2_frmsizeenum *f)
{
	const struct m1_fcc *fc = m1_fcc_find(f->pixel_format);
	size_t i, seen = 0;

	(void)file; (void)fh;

	if (!fc)
		fc = m1_fcc_find(V4L2_PIX_FMT_YUYV);
	for (i = 0; i < ARRAY_SIZE(m1_advertised); i++) {
		if (!(m1_advertised[i].fcc & fc->mask_bit))
			continue;
		if (seen++ != f->index)
			continue;
		f->type = V4L2_FRMSIZE_TYPE_DISCRETE;
		f->discrete.width = m1_advertised[i].w;
		f->discrete.height = m1_advertised[i].h;
		return 0;
	}
	return -EINVAL;
}

#define M1_RATE_MAX 32

static unsigned int m1_rates_extra(unsigned int *num, unsigned int *den, unsigned int n)
{
	const char *c = fps_list;
	unsigned int added = 0;

	while (c && *c && n + added < M1_RATE_MAX) {
		unsigned int a = 0, b = 1;
		bool any = false;

		while (*c == ' ' || *c == ',')
			c++;
		if (!*c)
			break;
		while (isdigit(*c)) {
			a = a * 10 + (*c - '0');
			c++;
			any = true;
		}
		if (*c == '/') {
			unsigned int d = 0;

			c++;
			while (isdigit(*c)) {
				d = d * 10 + (*c - '0');
				c++;
			}
			if (d)
				b = d;
		} else if (*c == '.') {
			unsigned int scale = 1, frac = 0;

			c++;
			while (isdigit(*c)) {
				frac = frac * 10 + (*c - '0');
				scale *= 10;
				c++;
			}
			b = scale;
			a = a * scale + frac;
		}
		if (!any || !a) {
			while (*c && *c != ',')
				c++;
			continue;
		}
		{
			unsigned int k;
			bool dup = false;

			for (k = 0; k < n + added; k++)
				if ((u64)num[k] * b == (u64)a * den[k]) {
					dup = true;
					break;
				}
			if (!dup) {
				num[n + added] = a;
				den[n + added] = b;
				added++;
			}
		}
		while (*c && *c != ',')
			c++;
	}
	return added;
}

static int m1_enum_frameintervals(struct file *file, void *fh, struct v4l2_frmivalenum *f)
{
	const struct m1_mode *m = m1_mode_find(f->width, f->height);
	const struct m1_adv *a = m1_adv_find(f->width, f->height);
	const struct m1_fcc *fc = m1_fcc_find(f->pixel_format);
	unsigned int num[M1_RATE_MAX], den[M1_RATE_MAX], n = 0, i;

	(void)file; (void)fh;

	if (!fc)
		fc = m1_fcc_find(V4L2_PIX_FMT_YUYV);
	if (!(m1_adv_fcc(f->width, f->height) & fc->mask_bit))
		return -EINVAL;

	if (m) {
		num[n] = m->rate_num; den[n++] = m->rate_den;
		if (m->interlaced) {
			num[n] = m->rate_num * 2; den[n++] = m->rate_den;
		}
	} else if (a) {
		if (a->fam60) {
			num[0] = 30000; den[0] = 1001;
			num[1] = 60000; den[1] = 1001;
		} else {
			num[0] = 25000; den[0] = 1000;
			num[1] = 50000; den[1] = 1000;
		}
		n = 2;

	} else {
		num[n] = m1_mode->rate_num; den[n++] = m1_mode->rate_den;
		if (m1_mode->interlaced) {
			num[n] = m1_mode->rate_num * 2; den[n++] = m1_mode->rate_den;
		}
		if (!a) {
			static bool warned;

			if (!warned) {
				warned = true;
				pci_info(pdev_own, "m1 frmival: asked about %ux%u, which is not on the published list; answering with the current mode %ux%u at %u.%02u rather than refusing, because OBS treats a refusal here as a range and falls back to its own hardcoded rate list\n",
					 f->width, f->height, m1_mode->w, m1_mode->h,
					 (100 * m1_mode->rate_num) / m1_mode->rate_den,
					 ((10000 * m1_mode->rate_num) / m1_mode->rate_den) % 100);
			}
		}
	}

	n += m1_rates_extra(num + n, den + n, n);

	for (i = 0; i < n; i++)
		if (i == f->index) {
			f->type = V4L2_FRMIVAL_TYPE_DISCRETE;
			f->discrete.numerator = den[i];
			f->discrete.denominator = num[i];
			return 0;
		}
	return -EINVAL;
}

static int m1_enum_input(struct file *file, void *fh, struct v4l2_input *i)
{
	(void)file; (void)fh;
	if (i->index > m1_input_max())
		return -EINVAL;
	if (i->index == M1_IN_COMPONENT)
		strscpy(i->name, "Component", sizeof(i->name));
	else if (i->index == M1_IN_DVI)
		strscpy(i->name, "DVI-D", sizeof(i->name));
	else
		strscpy(i->name, i->index ? "S-Video" : "Composite", sizeof(i->name));
	i->type = V4L2_INPUT_TYPE_CAMERA;
	i->std = m1_vdev->tvnorms;

	if (!std_geom)
		i->capabilities = 0;

	i->status = 0;
	if (atomic_read(&m1_brk_run) >= 5 && !m1_unlocked_reported) {
		m1_unlocked_reported = true;
		pci_info(pdev_own, "input: %d consecutive completions ended in WIN_SEQBRK - the certified line count disagrees with the timing the front end is producing. Not a claim about a source: an unplugged composite input still free-runs and closes windows (m1p-223010).\n",
			 atomic_read(&m1_brk_run));
	}
	return 0;
}

static int m1_g_input(struct file *file, void *fh, unsigned int *i)
{
	(void)file; (void)fh;
	*i = m1_input;
	return 0;
}

static int mst9c_presence(const char *where)
{
	u8 v14 = 0xee, v15 = 0xee;
	bool ok14, ok15;
	int busy = 100;

	i2c_recover();
	tw(0x0cfe8, 0x00001fffu);
	while (rd(0x0c008) & 0x880u) {
		msleep(1);
		if (--busy == 0)
			break;
	}
	ok14 = mst9c_read(0x0014, &v14);
	ok15 = mst9c_read(0x0015, &v15);
	if (!ok14 || !ok15) {
		pci_info(pdev_own, "m1 presence %s: slave 0x9c page 0 0x14/0x15 did not answer (0x14 = %02x, 0x15 = %02x, ee is the failure marker), so presence is UNKNOWN and reported as such\n",
			 where, v14, v15);
		return -EIO;
	}
	pci_info(pdev_own, "m1 presence %s: 0x9c page 0 0x14 = %02x, 0x15 = %02x, bit 3 = %d -> %s (%lu buffer(s) delivered, %d ms of ring time)\n",
		 where, v14, v15, (v15 >> 3) & 1, ((v15 >> 3) & 1) ? "SIGNAL on the analog input" : "no signal",
		 m1_done, m1_ring_ms);
	return ((v15 >> 3) & 1) ? 1 : 0;
}

static int m1_querystd(struct file *file, void *fh, v4l2_std_id *s)
{
	int p;

	(void)file; (void)fh;

	p = mst9c_presence("VIDIOC_QUERYSTD");
	if (p < 0)
		return p;
	*s = p ? m1_std : 0;
	return 0;
}

static int m1_g_std(struct file *file, void *fh, v4l2_std_id *s)
{
	(void)file; (void)fh;
	*s = m1_std;
	return 0;
}

static int m1_s_std(struct file *file, void *fh, v4l2_std_id norm)
{
	m1_note_call("VIDIOC_S_STD");
	v4l2_std_id pick;

	(void)file; (void)fh;

	switch (norm) {
	case V4L2_STD_NTSC_M:
	case V4L2_STD_NTSC_M_JP:
	case V4L2_STD_NTSC_443:
	case V4L2_STD_PAL_B:
	case V4L2_STD_PAL_D:
	case V4L2_STD_PAL_G:
	case V4L2_STD_PAL_H:
	case V4L2_STD_PAL_I:
	case V4L2_STD_PAL_M:
	case V4L2_STD_PAL_N:
	case V4L2_STD_PAL_Nc:
	case V4L2_STD_PAL_60:
	case V4L2_STD_SECAM_B:
	case V4L2_STD_SECAM_D:
	case V4L2_STD_SECAM_G:
	case V4L2_STD_SECAM_H:
	case V4L2_STD_SECAM_K:
	case V4L2_STD_SECAM_K1:
	case V4L2_STD_SECAM_L:
	case V4L2_STD_SECAM_LC:
		pick = norm;
		break;
	default:

		{
			static const v4l2_std_id m1_std_arms[] = {
				V4L2_STD_NTSC_M, V4L2_STD_NTSC_M_JP, V4L2_STD_NTSC_443,
				V4L2_STD_PAL_B, V4L2_STD_PAL_D, V4L2_STD_PAL_G, V4L2_STD_PAL_H,
				V4L2_STD_PAL_I, V4L2_STD_PAL_M, V4L2_STD_PAL_N, V4L2_STD_PAL_Nc,
				V4L2_STD_PAL_60, V4L2_STD_SECAM_B, V4L2_STD_SECAM_D,
				V4L2_STD_SECAM_G, V4L2_STD_SECAM_H, V4L2_STD_SECAM_K,
				V4L2_STD_SECAM_K1, V4L2_STD_SECAM_L, V4L2_STD_SECAM_LC,
			};
			size_t ai;

			pick = 0;
			for (ai = 0; ai < ARRAY_SIZE(m1_std_arms); ai++) {
				if (norm & m1_std_arms[ai]) {
					pick = m1_std_arms[ai];
					break;
				}
			}
			if (!pick) {
				pci_info(pdev_own, "m1 std: refused %016llx - it shares no bit with any standard the vendor's switch has an arm for (see --get-std / ENUMSTD for the list)\n",
					 (unsigned long long)norm);
				return -EINVAL;
			}
			pci_info(pdev_own, "m1 std: %016llx is a %d-bit group mask, resolved to the first standard this driver has an arm for: %s - the vendor's switch takes one code, so a group has to be resolved rather than refused (notes/796)\n",
				 (unsigned long long)norm, (int)hweight64(norm), m1_std_name(pick));
		}
		break;
	}
	m1_std = pick;
	m1_std_apply("VIDIOC_S_STD");

	if (std_geom) {
		int code = 0;
		bool bit4 = false, is50 = false;
		unsigned int ow = m1_mode->w, oh = m1_mode->h;

		m1_std_code(m1_std, &code, &bit4, &is50);
		if (vb2_is_busy(&m1_q))
			pci_info(pdev_own, "m1 std: %s is a %d Hz standard but the queue is streaming, so the geometry stays at %ux%u - VIDIOC_S_FMT is the only way to change line counts and it refuses while busy\n",
				 m1_std_name(m1_std), is50 ? 50 : 60, ow, oh);
		else if (m1_fmt_user) {

			pci_info(pdev_own, "m1 std: %s is a %d Hz standard but VIDIOC_S_FMT already chose %ux%u explicitly, so the geometry is left alone - the standard and the window disagree, which is a supported combination (notes/764-767) and the pairing exists only for applications that cannot name a size\n",
				 m1_std_name(m1_std), is50 ? 50 : 60, ow, oh);
		} else {
			const struct m1_mode *want = m1_mode_find(720, is50 ? 576 : 480);

			if (want && want != m1_mode && m1_geom_busy()) {
				pci_warn(pdev_own, "m1 std: the %d Hz pairing to %ux%u is NOT written - a stream is active, and rewriting the line-count cells under it hung the host twice (notes/780/781)\n",
					 is50 ? 50 : 60, want->w, want->h);
			} else if (want && want != m1_mode && !m1_mode_apply(want)) {
				m1_geom_quiesce("VIDIOC_S_STD pairing the mode");
				m1_geom_issue(m1_geom, "at VIDIOC_S_STD, endpoint quiesced");
				if (m1_ctl_mode)
					v4l2_ctrl_s_ctrl(m1_ctl_mode, m1_mode_index(want));
				pci_info(pdev_own, "m1 std: %s is a %d Hz standard, so the VI moved from %ux%u to %ux%u (%d lines per field, payload %u bytes). A standard change now completes the pairing an application cannot express through its menus\n",
					 m1_std_name(m1_std), is50 ? 50 : 60, ow, oh, want->w, want->h,
					 want->interlaced ? want->h / 2 : want->h, want->w * want->h * 2u);
			}
		}
	}
	if (m1_std & (V4L2_STD_PAL | V4L2_STD_SECAM))
		pci_info(pdev_own, "m1 std: %s selected on the front end; the VI is currently %ux%u (%d lines per field) - if that is not the 625-line pairing, expect a PARTIAL picture until VIDIOC_S_FMT selects the matching mode (notes/768)\n",
			 m1_std_name(m1_std), m1_mode->w, m1_mode->h,
			 m1_mode->interlaced ? m1_mode->h / 2 : m1_mode->h);
	return 0;
}

#define M1_CID_MODE (V4L2_CID_USER_BASE + 1)

static const char *const m1_mode_items[] = {
	"720x480 29.97 (certified)", "720x240 59.94", "720x288 50", "720x576 25",
};

static struct v4l2_ctrl_handler m1_ctlh;

static void m1_mode_pending(const char *when)
{
	if (m1_pending_mode < 0 || vb2_is_busy(&m1_q))
		return;

	if (m1_mode_set((u32)m1_pending_mode) == 0)
		pci_info(pdev_own, "m1 ctl: the pending mode landed %s, with the queue idle\n", when);
}

static int m1_mode_index(const struct m1_mode *m)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(m1_modes); i++)
		if (&m1_modes[i] == m)
			return (int)i;
	return 0;
}

static bool m1_mode_live_allowed(void)
{
	return mode_live >= 0 ? !!mode_live : !!geom_live;
}

static int m1_mode_set(u32 idx)
{
	const struct m1_mode *m;

	pci_info(pdev_own, "m1 ctl: mode change reached, idx %u\n", idx);
	if (idx >= ARRAY_SIZE(m1_modes))
		return -EINVAL;

	if (vb2_is_busy(&m1_q)) {
		m1_pending_mode = (int)idx;
		m1_pending_from = m1_mode_index(m1_mode);
		if (m1_ctl_mode)
			__v4l2_ctrl_s_ctrl(m1_ctl_mode, m1_pending_mode);
		pci_info(pdev_own, "m1 ctl: mode %u (%s) noted as pending; the ring is running and a line count cannot change under it (notes/733), so it lands when the queue next goes idle - OBS restarts the source on this return, which is enough\n",
			 idx, idx < ARRAY_SIZE(m1_mode_items) ? m1_mode_items[idx] : "?");
		return -EBUSY;
	}

	if (!m1_mode_live_allowed() && m1_runs) {
		m1_pending_mode = (int)idx;
		m1_pending_from = m1_mode_index(m1_mode);
		pci_info(pdev_own, "m1 ctl: mode %u (%s) NOT applied - the ring has already delivered %lu buffer(s) and this build refuses a post-delivery line-count change (mode_live=%d, geom_live=%d). The same ordering is allowed for VIDIOC_S_FMT when geom_live=1 and was measured working in notes/798; set mode_live=1 or 0 to decide the control independently\n",
			 idx, idx < ARRAY_SIZE(m1_mode_items) ? m1_mode_items[idx] : "?", m1_runs,
			 mode_live, geom_live);
		return -EBUSY;
	}
	if (m1_geom_busy()) {
		m1_pending_mode = (int)idx;
		m1_pending_from = m1_mode_index(m1_mode);
		pci_info(pdev_own, "m1 ctl: mode %u refused, an application is streaming; noted as pending instead\n", idx);
		return -EBUSY;
	}
	m1_pending_mode = -1;
	m = &m1_modes[idx];
	if (m == m1_mode)
		return 0;
	if (m1_mode_apply(m))
		return -EINVAL;
	m1_geom_quiesce("VIDIOC_S_CTRL on the mode control");
	m1_geom_issue(m1_geom, "at VIDIOC_S_CTRL, endpoint quiesced");
	pci_info(pdev_own, "m1 ctl: mode control selected %ux%u %s, payload %u bytes - the frame format follows the control, not the standard (notes/778)\n",
		 m->w, m->h, m->interlaced ? "interlaced" : "progressive", m->w * m->h * 2u);
	return 0;
}

static int m1_ctrl_s_ctrl(struct v4l2_ctrl *c)
{

	pci_info(pdev_own, "m1 ctl: VIDIOC_S_CTRL entry, id %08x value %d (mode_live=%d, m1_runs=%lu, streaming=%d, ring_armed=%d)\n",
		 c->id, c->val, mode_live, m1_runs, (int)READ_ONCE(m1_streaming),
		 (int)READ_ONCE(m1_ring_armed));
	if (c->id != M1_CID_MODE)
		return -EINVAL;
	return m1_mode_set(c->val);
}

static const struct v4l2_ctrl_ops m1_ctrl_ops = { .s_ctrl = m1_ctrl_s_ctrl };

static int mode_writable;
module_param(mode_writable, int, 0444);
MODULE_PARM_DESC(mode_writable, "1 = make the Frame format control writable. Default 0: writing frame_format froze the host instantly (notes/793) with an empty pstore and no lockup report, so the menu is published read-only and VIDIOC_S_FMT is the supported way to choose a size.");

static int m1_controls_init(struct pci_dev *p)
{
	struct v4l2_ctrl_config cfg = {
		.ops = &m1_ctrl_ops,
		.id = M1_CID_MODE,
		.name = "Frame format",
		.type = V4L2_CTRL_TYPE_MENU,
		.min = 0,
		.max = ARRAY_SIZE(m1_modes) - 1,
		.def = 0,
		.qmenu = m1_mode_items,

		.flags = mode_writable ? 0 : V4L2_CTRL_FLAG_READ_ONLY,
	};

	if (ARRAY_SIZE(m1_modes) != ARRAY_SIZE(m1_mode_items)) {
		pci_warn(p, "m1 ctl: the mode table has %zu rows and the control menu has %zu items; refusing to register a menu that could offer a mode VIDIOC_S_FMT would reject\n",
			 ARRAY_SIZE(m1_modes), ARRAY_SIZE(m1_mode_items));
		return -EINVAL;
	}
	v4l2_ctrl_handler_init(&m1_ctlh, 1);
	m1_ctl_mode = v4l2_ctrl_new_custom(&m1_ctlh, &cfg, NULL);
	if (m1_ctlh.error) {
		pci_warn(p, "m1 ctl: the Frame format control could not be registered (%d); the mode stays reachable through VIDIOC_S_FMT only\n",
			 m1_ctlh.error);
		v4l2_ctrl_handler_free(&m1_ctlh);
		return m1_ctlh.error;
	}
	m1_vdev->ctrl_handler = &m1_ctlh;

	v4l2_ctrl_s_ctrl(m1_ctl_mode, m1_mode_index(m1_mode));
	pci_info(p, "m1 ctl: registered the %s control with %zu items - an application that hides the Resolution combo can still set the frame format (notes/778)\n",
		 cfg.name, ARRAY_SIZE(m1_mode_items));
	return 0;
}

static int m1_g_parm(struct file *file, void *fh, struct v4l2_streamparm *a)
{
	(void)file; (void)fh;
	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	memset(&a->parm, 0, sizeof(a->parm));
	a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;

	a->parm.capture.timeperframe.numerator = m1_mode->rate_den;
	a->parm.capture.timeperframe.denominator = m1_frame ? m1_mode->rate_num
							   : m1_mode->rate_num * 2;
	return 0;
}

static int m1_s_parm(struct file *file, void *fh, struct v4l2_streamparm *a)
{
	m1_note_call("VIDIOC_S_PARM");
	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	{
		struct v4l2_fract *w = &a->parm.capture.timeperframe;
		unsigned int wn = m1_mode->rate_den, wd = m1_frame ? m1_mode->rate_num
							  : m1_mode->rate_num * 2;

		if (w->numerator && w->denominator &&
		    (u64)w->numerator * wd != (u64)w->denominator * wn)
			pci_info(pdev_own, "m1 parm: %s asked for %u/%u s per frame (%u.%02u fps); the mode is %ux%u and the ring delivers %u.%02u, because the cadence is the source's, not a register we can set. Keeping the mode value.\n",
				 current->comm, w->numerator, w->denominator,
				 (100 * w->denominator) / w->numerator,
				 ((10000 * w->denominator) / w->numerator) % 100,
				 m1_mode->w, m1_mode->h,
				 (100 * wd) / wn, ((10000 * wd) / wn) % 100);
	}

	return m1_g_parm(file, fh, a);
}

static const struct v4l2_ioctl_ops m1_ioctl_ops = {
	.vidioc_querycap		= m1_querycap,
	.vidioc_enum_fmt_vid_cap	= m1_enum_fmt,
	.vidioc_g_fmt_vid_cap		= m1_g_fmt,
	.vidioc_s_fmt_vid_cap		= m1_s_fmt,
	.vidioc_try_fmt_vid_cap		= m1_try_fmt,	.vidioc_enum_framesizes		= m1_enum_framesizes,
	.vidioc_enum_frameintervals	= m1_enum_frameintervals,
	.vidioc_enum_input		= m1_enum_input,
	.vidioc_g_input			= m1_g_input,
	.vidioc_s_input			= m1_s_input,
	.vidioc_g_std			= m1_g_std,
	.vidioc_querystd		= m1_querystd,
	.vidioc_s_std			= m1_s_std,
	.vidioc_g_parm			= m1_g_parm,
	.vidioc_s_parm			= m1_s_parm,
	.vidioc_reqbufs			= vb2_ioctl_reqbufs,
	.vidioc_create_bufs		= vb2_ioctl_create_bufs,
	.vidioc_prepare_buf		= vb2_ioctl_prepare_buf,
	.vidioc_querybuf		= vb2_ioctl_querybuf,
	.vidioc_qbuf			= vb2_ioctl_qbuf,
	.vidioc_dqbuf			= vb2_ioctl_dqbuf,
	.vidioc_expbuf			= vb2_ioctl_expbuf,
	.vidioc_streamon		= vb2_ioctl_streamon,
	.vidioc_streamoff		= vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations m1_fops = {
	.owner			= THIS_MODULE,
	.open			= v4l2_fh_open,
	.release		= vb2_fop_release,
	.read			= vb2_fop_read,
	.poll			= vb2_fop_poll,
	.unlocked_ioctl		= video_ioctl2,
	.mmap			= vb2_fop_mmap,
};

static int m1_register(struct pci_dev *p)
{
	int ret;

	ret = v4l2_device_register(&p->dev, &m1_v4l2);
	if (ret) {
		pci_err(p, "m1: v4l2_device_register failed (%d)\n", ret);
		return ret;
	}
	strscpy(m1_v4l2.name, DRV_NAME, sizeof(m1_v4l2.name));
	INIT_WORK(&m1_cap_work, m1_cap_func);
	INIT_DELAYED_WORK(&m1_rearm_work, m1_rearm_func);
	m1_q.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	m1_q.io_modes = VB2_MMAP | VB2_USERPTR | VB2_DMABUF | VB2_READ;
	m1_q.lock = &m1_lock;
	m1_q.ops = &m1_qops;
	m1_q.mem_ops = &vb2_vmalloc_memops;
	m1_q.gfp_flags = GFP_KERNEL;
	m1_q.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	ret = vb2_queue_init(&m1_q);
	if (ret) {
		pci_err(p, "m1: vb2_queue_init failed (%d)\n", ret);
		v4l2_device_unregister(&m1_v4l2);
		return ret;
	}
	m1_vdev = video_device_alloc();
	if (!m1_vdev) {
		v4l2_device_unregister(&m1_v4l2);
		return -ENOMEM;
	}
	m1_vdev->fops = &m1_fops;
	m1_vdev->ioctl_ops = &m1_ioctl_ops;
	m1_vdev->release = video_device_release;
	m1_vdev->v4l2_dev = &m1_v4l2;
	m1_vdev->queue = &m1_q;
	m1_vdev->lock = &m1_lock;
	m1_vdev->vfl_dir = VFL_DIR_RX;
	m1_vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;

	switch (std_sel) {
	case 0:
	case 1: m1_std = V4L2_STD_NTSC_M; break;
	case 2: m1_std = V4L2_STD_NTSC_M_JP; break;
	case 4: m1_std = V4L2_STD_NTSC_443; break;
	case 16: m1_std = V4L2_STD_PAL_B; break;
	case 32: m1_std = V4L2_STD_PAL_D; break;
	case 64: m1_std = V4L2_STD_PAL_G; break;
	case 128: m1_std = V4L2_STD_PAL_H; break;
	case 256: m1_std = V4L2_STD_PAL_I; break;
	case 512: m1_std = V4L2_STD_PAL_M; break;
	case 1024: m1_std = V4L2_STD_PAL_N; break;
	case 4096: m1_std = V4L2_STD_PAL_60; break;
	case 8192: m1_std = V4L2_STD_SECAM_B; break;
	default:
		pci_warn(p, "m1 std: std_sel=%d is not a vendor standard bit (1 NTSC-M, 2 NTSC-M-J, 4 NTSC-4.43, 16 PAL-B, 64 PAL-G, 512 PAL-M, 1024 PAL-N, 4096 PAL-60, 8192 SECAM-B); keeping NTSC-M\n",
			 std_sel);
		m1_std = V4L2_STD_NTSC_M;
		break;
	}
	pci_info(p, "m1 std: %s at load (%s)\n", m1_std_name(m1_std),
		 "written to slave 0x88 at every STREAMON and on VIDIOC_S_STD");

	m1_vdev->tvnorms = V4L2_STD_NTSC_M | V4L2_STD_NTSC_M_JP | V4L2_STD_NTSC_443 |
			   V4L2_STD_PAL_B | V4L2_STD_PAL_D | V4L2_STD_PAL_G |
			   V4L2_STD_PAL_H | V4L2_STD_PAL_I | V4L2_STD_PAL_M |
			   V4L2_STD_PAL_N | V4L2_STD_PAL_Nc | V4L2_STD_PAL_60 |
			   V4L2_STD_SECAM_B | V4L2_STD_SECAM_D | V4L2_STD_SECAM_G |
			   V4L2_STD_SECAM_H | V4L2_STD_SECAM_K | V4L2_STD_SECAM_K1 |
			   V4L2_STD_SECAM_L | V4L2_STD_SECAM_LC;
	strscpy(m1_vdev->name, "saa7160", sizeof(m1_vdev->name));
	video_set_drvdata(m1_vdev, p);

	m1_controls_init(p);
	ret = video_register_device(m1_vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		pci_err(p, "m1: video_register_device failed (%d)\n", ret);
		video_device_release(m1_vdev);
		m1_vdev = NULL;
		v4l2_device_unregister(&m1_v4l2);
		return ret;
	}
	m1_registered = true;
	pci_info(p, "m1: registered /dev/video%d - YUYV %dx%d, pitch %d, %d bytes per buffer, field %s\n",
		 m1_vdev->index, m1_fw, m1_fh, m1_pitch,
		 m1_pay, m1_field ? "ALTERNATE(FID)" : "INTERLACED");
	return 0;
}

static void m1_unregister(void)
{
	if (!m1_registered)
		return;
	WRITE_ONCE(m1_streaming, false);
	WRITE_ONCE(serv_active, false);
	cancel_work_sync(&m1_cap_work);
	cancel_delayed_work_sync(&m1_rearm_work);
	pci_info(pdev_own, "m1: total %lu buffer(s) delivered across this module's life; %lu completion(s) with no buffer queued\n",
		 m1_done, m1_empty);
	v4l2_ctrl_handler_free(&m1_ctlh);
	video_unregister_device(m1_vdev);
	m1_vdev = NULL;
	v4l2_device_unregister(&m1_v4l2);
	m1_registered = false;
}

static const struct pci_device_id id_table[] = {

	{ PCI_DEVICE_SUB(0x1131, 0x7160, 0x7517, 0x12ab) },
	{ }
};
MODULE_DEVICE_TABLE(pci, id_table);

static int saa_probe(struct platform_device *pd)
{
	struct pci_dev *p = to_pci_dev(pd->dev.parent);
	struct saa7160_dev *dev;

	unsigned long t0;
	u8 rev = 0;
	u16 devsta = 0;
	int ret = 0;

	if (pdev_own) {
		pci_info(p, "a second matching function is not driven by M0: one endpoint, one buffer, one MSI owner (spec 457 s13 item 5)\n");
		return -EBUSY;
	}

	if (pcie_capability_read_word(p, PCI_EXP_DEVSTA, &devsta) == 0 && devsta)
		pcie_capability_write_word(p, PCI_EXP_DEVSTA, devsta);
	ret = pcim_enable_device(p);
	if (ret)
		return ret;
	pci_read_config_byte(p, PCI_REVISION_ID, &rev);
	if (rev == 0xff) {
		pci_err(p, "config space all-ones: endpoint off the bus\n");
		saa7160_wlog_dump(dev, "this client found config space all-ones at its own door");
		return -ENODEV;
	}

	{
		struct saa7160_dev **sdp = pd->dev.platform_data;

		dev = *sdp;
		core_ctx = dev;
		if (!dev || !dev->mmio || !dev->dma_v) {
			dev_err(&p->dev, "core context incomplete: no BAR0 or no shared buffer\n");
			return -EBUSY;
		}
	}
	INIT_DELAYED_WORK(&m1_beat_work, m1_beat_func);
	INIT_DELAYED_WORK(&m1_watch_work, m1_watch_func);
	if (dev->bar0_len < MAP_LEN) {
		dev_err(&p->dev, "core maps %lu bytes of BAR0, this client reads %d\n",
			dev->bar0_len, MAP_LEN);
		return -EOVERFLOW;
	}
	if (dev->vi_off != DATA_OFF || dev->vi_pages != MAP_PAGES ||
	    dev->ai_off != AI_DATA_OFF || dev->ai_pages != SAA7160_AI_PAGES) {
		dev_err(&p->dev, "core's map (VI 0x%x x %u, AI 0x%x x %u) is not this client's (VI 0x%x x %u, AI 0x%x x %u): rebuild core and client together\n",
			dev->vi_off, dev->vi_pages, dev->ai_off, dev->ai_pages,
			DATA_OFF, MAP_PAGES, AI_DATA_OFF, SAA7160_AI_PAGES);
		return -EOVERFLOW;
	}
	mmio = core_ctx->mmio;
	dma_v = core_ctx->dma_v;
	dma_p = core_ctx->dma_p;
	dma_sz = core_ctx->dma_sz;

	if (dma_sz < AI_REACH_OFF + AI_DUMP_BYTES) {
		dev_err(&p->dev, "the core's coherent buffer is %u KiB but this client's layout reads to 0x%x: the two modules were not built together. Refusing to bind.\n",
			(unsigned int)(dma_sz / 1024), AI_REACH_OFF + AI_DUMP_BYTES);
		return -EOVERFLOW;
	}

	{
		u32 d0 = saa7160_mmio_read(dev, 0x0000), d1 = saa7160_mmio_read(dev, 0x8000);

		if (d0 == 0xffffffffu && d1 == 0xffffffffu) {
			dev_err(&p->dev, "BAR0 answers nothing at the client's door (0x0000 = %08x, 0x8000 = %08x): the endpoint is gone. Refusing the ladder instead of writing 180 beats into a dead window.\n",
				d0, d1);
			saa7160_wlog_dump(dev, "client found the endpoint unanswering");
			return -ENOTTY;
		}
	}
	pci_info(p, "engine status at bind: 0xc008 = %08x, 0xb008 = %08x\n", rd(0xc008), rd(0xb008));
	pci_info(p, "subsys=%04x:%04x rev=%02x: M0 ladder starting\n", p->subsystem_vendor,
		 p->subsystem_device, rev);
	pdev_own = p;
	m1_ctx = dev;
	atomic_set(&msi_count, 0);
	atomic_set(&serv_runs, 0);
	atomic_set(&serv_breaks, 0);
	if (mode > 0 && (unsigned int)mode < ARRAY_SIZE(m1_modes)) {

		pci_info(pdev_own, "m1 mode: mode=%d asking for %ux%u is not applied. Bring-up is certified %ux%u and stays that way; the mode is offered by VIDIOC_S_FMT instead, which is the ordering this card accepts (ENUM_FRAMESIZES lists what is available)\n",
			 mode, m1_modes[mode].w, m1_modes[mode].h, m1_modes[0].w, m1_modes[0].h);
	}
	m1_mode_apply(&m1_modes[0]);
	win_total = win_live = poll_total = poll_breaks = 0;
	INIT_WORK(&serv_work, serv_func);

	if (request_threaded_irq(pci_irq_vector(p, 0), vi_irq, NULL,
				 IRQF_SHARED | IRQF_COND_ONESHOT, DRV_NAME, pd)) {
		dev_err(&p->dev, "request_irq on the core's MSI vector failed\n");

		pdev_own = NULL;
		return -EBUSY;
	}
	msi_owned = true;

	tracing = true;
	t0 = jiffies;
	dcs_bringup();
	clk_bringup();
	dcs_clear("after the clock bring-up, certified TW 19");
	mmu_ready_probe();
	mmu_program();
	gpio_vendor_init();
	greg_routing();
	replay_unit();
	if (pagestrobe) {

		tw(0x0eff0, 0x00000001u);
		tw(0x0fff0, 0x00000001u);
		tw(0x0bfe8, 0x00001fffu);
		pci_info(pdev_own, "pagestrobe: 0x0eff0 = 1, 0x0fff0 = 1, 0x0bfe8 = 0x1fff written at the vendor's own position, per disassembly of SA7160.X64.SYS 0x64ad0 (notes/521)\n");
	}
	gpio_hwchoreo();
	msi_page_init();
	if (d94pre) {

		u32 est = rd(0xc008);

		if (est == 0xffffffffu || est == 0xdeadabba)
			pci_err(pdev_own, "d94 PRE: engine 1 status 0xc008 = %08x, skipping the inherited-state dump\n", est);
		else
			fe_map_dump("PRE");
	}
	if (i2cplay_at == 1) {

		i2c_play_stream();
		if (i2cplay && *i2cplay)
			fe_map_dump("REPLAY");
	}
	if (d88) {

		dump88(0x88, "BEFORE the front-end block");
		if (d88x)
			dump88((u8)d88x, "DELIBERATE PROBE (notes/740: if this slave is absent the engine is poisoned for the rest of this load)");
	}

	mst9c_state_carry();
	mst9c_poll_route();

	if (fe_bringup() < 0)
		pci_warn(pdev_own, "front-end bring-up reported an error; continuing, because the fault tolerance on this bus is the vendor's own (note 366)\n");
	fe88_late_apply("after the front-end block, before BAM0");

	m1_route_verify("at bind, analog route as the front-end block left it");
	mst9c_dvi_bringup(mst_dvi);
	if (mst9c) {
		mst9c_block();
		mst9c_shape_cmp();
		mst9c_adc_probe();
		mst9c_adc_detect();
		mst9c_digital_dump();
		mst9c_digital_arm();
		mst9c_adc_pulse();
		mst9c_adc_phase();
	}
	if (prestart_ms > 0) {
		pci_info(pdev_own, "prestart: waiting %d ms between the front end and the VI start ladder (notes/505)\n", prestart_ms);
		msleep(prestart_ms);
	}
	ladder_run(1);
		if (!mmu_pte_ok)
			pci_err(p, "hold skipped: the MMU never confirmed it translated our page tables, so a hold would only measure interrupts over a dead datapath\n");
		stream_units();
		msi_mask();
		cgu_chart();
		dcs_clear("first write of the hold, certified TW 1866");
		tracing = false;
		pci_info(p, "traced %d bring-up write(s) (trace_writes=%d); the hold is not traced\n", tw_count, trace_writes);

		honesty_sample("after the ladder");
		if (m1) {

			int mret = m1_register(p);

			if (mret) {
				pci_err(p, "m1: /dev/videoN could not be registered (%d); quiescing, the endpoint is idle\n",
					mret);
				quiesce();
				return 0;
			} else {
				if (m1_arm)
					m1_ring_arm("at the end of the ladder, the position hold_run() has always occupied");
				else
					pci_info(p, "m1_arm=0: the ring will not be armed until VIDIOC_STREAMON (the shape that measured zero completions in m1p-190918)\n");
				pci_info(p, "m1: the node is live. Buffers are delivered between VIDIOC_STREAMON and STREAMOFF; the payload dump happens at rmmod. hold_ms=%d is unused in this mode.\n",
					 hold_ms);
				return 0;
			}
		}
		snap_buffer("end of the ladder");
		if (mmu_pte_ok)
			hold_run();
	tw(0x0fe8, 0x000003ff);
	tw(0x0000, 0x00010000);
	tw(0x0000, 0);
	tail_parityfix();
	if (sunit > 0)
		sunit_series("the M0 one-shot path, before quiesce", 3);
	quiesce();
	honesty_sample("final");
	buffer_delta("final");
	dump_and_verify();
	audio_dump();

	report_and_verdict(0, (jiffies - t0) * 1000 / HZ);
	vfree(snap_buf);
	snap_buf = NULL;
	if (sweepvi) {
		u32 off;

		pci_info(p, "=== M0 post-quiesce register sweep (VI0 page, all below 0x1000), same point as the certified deferred sweep ===\n");
		rd_in_sweep = 1;
		for (off = 0; off < 0x1000; off += 4)
			pci_info(p, "reg %06x = %08x\n", off, rd(off));
	}

	if (sweepall) {

		static const struct { u32 first, last; } sw[] = {
			{ 0x13000, 0x131fc }, { 0x13200, 0x1324c },
			{ 0x13400, 0x134fc },
			{ 0x12000, 0x12028 }, { 0x12ffc, 0x12ffc },
			{ 0x8000, 0x807c },
			{ 0x9004, 0x9008 }, { 0x9040, 0x9044 },
			{ 0xc000, 0xc01c }, { 0xc028, 0xc028 }, { 0xcfd0, 0xcffc },
			{ 0xb000, 0xb01c }, { 0xb028, 0xb028 }, { 0xbfd0, 0xbffc },
			{ 0xe000, 0xe01c },
			{ 0xafc0, 0xafc4 }, { 0xafd8, 0xafdc },
			{ 0xaff0, 0xaff0 }, { 0xaffc, 0xaffc },
			{ 0x1000, 0x13fc },
			{ 0x6ffc, 0x6ffc }, { 0x7ffc, 0x7ffc },
			{ 0x8ffc, 0x8ffc }, { 0x9ffc, 0x9ffc }, { 0xa004, 0xa014 },
			{ 0xf000, 0xf014 }, { 0xf038, 0xf03c }, { 0xfff0, 0xfffc },
			{ 0x14000, 0x14000 }, { 0x1400c, 0x14010 },
			{ 0x14040, 0x14040 }, { 0x14fe0, 0x14fe4 },
		};
		size_t q;
		u32 off;

		pci_info(p, "=== M0 page sweep, the same windows the prototype sweeps (note 479) ===\n");
		for (q = 0; q < ARRAY_SIZE(sw); q++)
			for (off = sw[q].first; off <= sw[q].last; off += 4)
				pci_info(p, "SWEEP %06x = %08x\n", off, rd(off));
		rd_in_sweep = 0;
	}
	rd_report();
	pci_info(p, "=== done: M0 pass over, BAR0 left quiesced; rmmod to release it ===\n");
	return 0;
}

static void saa_remove(struct platform_device *pd)
{
	struct pci_dev *p = to_pci_dev(pd->dev.parent);

	if (pdev_own != p)
		return;

	if (mmio) {
		tw(0x6004, 0);
		tw(0x7004, 0x80000000);
		tw(0x0000, 0);
		tw(0xafe0, 0xffffffff);
		tw(0xafe4, 0xffffffff);
		msleep(50);
	}

	if (msi_owned) {
		free_irq(pci_irq_vector(p, 0), pd);
		msi_owned = false;
	}
	WRITE_ONCE(serv_active, false);
	WRITE_ONCE(m1_quitting, true);
	cancel_work_sync(&serv_work);
	cancel_work_sync(&m1_cap_work);
	cancel_delayed_work_sync(&m1_rearm_work);
	cancel_delayed_work_sync(&m1_beat_work);
	cancel_delayed_work_sync(&m1_watch_work);
	if (m1_registered) {
		m1_counts("at rmmod");

		honesty_sample("at rmmod, M1");

		m1_unregister();
	}

	mmio = NULL;
	dma_v = NULL;
	pdev_own = NULL;
}

static int saa_pl_probe(struct platform_device *pd)
{
	struct pci_dev *p = to_pci_dev(pd->dev.parent);

	if (!p) {
		dev_err(&pd->dev, "child has no PCI parent: the core is not the one we expect\n");
		return -ENODEV;
	}
	dev_info(&pd->dev, "bound to the core's endpoint %s\n", pci_name(p));
	return saa_probe(pd);
}

static int saa_pl_remove(struct platform_device *pd)
{
	saa_remove(pd);
	return 0;
}

static void saa_pl_shutdown(struct platform_device *pd)
{
	struct pci_dev *p = to_pci_dev(pd->dev.parent);

	if (pdev_own != p || !mmio)
		return;
	tw(0x6004, 0);
	tw(0x7004, 0x80000000);
	tw(0x0000, 0);
	tw(0xafe0, 0xffffffff);
	tw(0xafe4, 0xffffffff);
	pci_info(p, "shutdown: the video endpoint was quiesced on the power-off path - unit 0 off, unit 1 soft reset, VI page stopped, MSI masked. Bounded deliberately: no filesystem, no work join, no videobuf2 teardown here.\n");
}

static struct platform_driver saa_pl_driver = {
	.probe	= saa_pl_probe,
	.remove	= saa_pl_remove,
	.shutdown	= saa_pl_shutdown,
	.driver	= { .name = "saa7160-video", },
};
module_platform_driver(saa_pl_driver);
