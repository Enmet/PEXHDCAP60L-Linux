#ifndef _SAA7160_CORE_H_
#define _SAA7160_CORE_H_

#include <linux/mutex.h>
#include <linux/types.h>

struct pci_dev;
struct platform_device;

#define SAA7160_CHILD_VIDEO	"saa7160-video"
#define SAA7160_CHILD_AUDIO	"saa7160-audio"

#define SAA7160_DMA_KB		6144u
#define SAA7160_PTAB_CH0	0x0000u

#define SAA7160_PTAB_CH1	0x10000u
struct saa7160_dev;

u32 saa7160_mmio_read(struct saa7160_dev *sd, u32 off);
int saa7160_i2c_heal(struct saa7160_dev *sd);

#define SAA7160_DATA_OFF	0x20000u
#define SAA7160_AI_OFF		0x500000u
#define SAA7160_PTAB_AI0	0x5f0000u
#define SAA7160_PTAB_AI1	0x5f8000u

#define SAA7160_VI_PAGES	1024u
#define SAA7160_AI_PAGES	48u

#define SAA7160_PTAB_VI_ENTRIES	1024u
#define SAA7160_PTAB_AI_ENTRIES	512u
#define SAA7160_PTAB_ENTRIES	512u

struct saa7160_dev {

	bool	probe_was_cold;
	struct pci_dev	*pdev;

	void __iomem	*mmio;
	unsigned long	bar0_len;

	u8		*dma_v;
	dma_addr_t	dma_p;
	size_t		dma_sz;

	unsigned int	vi_off;
	unsigned int	vi_pages;
	unsigned int	ai_off;
	unsigned int	ai_pages;

	struct mutex	lock;

	struct platform_device *children[2];
	int		nchildren;

	bool		bringup_done;
};

void saa7160_ai_arm(struct saa7160_dev *sd, unsigned int kick_ms, int tables);
void saa7160_ai_stop(struct saa7160_dev *sd);

int saa7160_ai_boot(struct saa7160_dev *sd);

void saa7160_wlog(struct saa7160_dev *sd, u32 off, u32 val, char issuer);
void saa7160_wlog_dump(struct saa7160_dev *sd, const char *why);
void saa7160_ai_stamp_scan(struct saa7160_dev *sd, const char *why);

void saa7160_dma_map_build(struct saa7160_dev *sd);

struct saa7160_fe_op {
	u8	sla;
	u8	reg;
	u8	val;
	u8	delay_ms;
};

const struct saa7160_fe_op *saa7160_fe_c650(unsigned int *n);

#endif
