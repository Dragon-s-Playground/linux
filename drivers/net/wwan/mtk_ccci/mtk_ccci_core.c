// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6771 (MD6293) integrated cellular modem CCCI core driver
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/mm.h>
#include <linux/mfd/mt6358/registers.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/random.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>
#include <linux/vmalloc.h>

#include "mtk_ccci.h"

#define CCCI_TAG_NAME_LEN_V2		64
#define CCB_CACHE_MIN_SIZE		(2 * 1024 * 1024)

struct ccci_tag_v2 {
	char tag_name[CCCI_TAG_NAME_LEN_V2];
	u32 data_offset;
	u32 data_size;
	u32 next_tag_offset;
} __packed;

struct ccci_tag_md_info {
	u64 base_addr;
	u32 size;
	u8 md_id;
	u8 err_no;
	u8 md_type;
	u8 ver;
	u32 reserved[2];
} __packed;

struct ccci_tag_smem_layout {
	u64 base_addr;
	u32 ap_md1_smem_offset;
	u32 ap_md1_smem_size;
	u32 ap_md3_smem_offset;
	u32 ap_md3_smem_size;
	u32 md1_md3_smem_offset;
	u32 md1_md3_smem_size;
	u32 total_smem_size;
	u32 pad;
};

struct ccci_tag_ccb_info {
	u64 addr;
	u32 size;
	u32 pad;
};

struct ccci_smem_template {
	u32 id;
	u32 offset;
	u32 size;
	u32 flags;
};

/* Exact md1_6293_noncacheable_fat layout from vendor eccci/ccci_modem.c */
static const struct ccci_smem_template md6293_nc_template[] = {
	{ SMEM_USER_RAW_MDCCCI_DBG,	0,		2 * 1024,		0 },
	{ SMEM_USER_RAW_MDSS_DBG,	2 * 1024,	10 * 1024,		0 },
	{ SMEM_USER_RAW_RESERVED,	12 * 1024,	46 * 1024,		0 },
	{ SMEM_USER_RAW_RUNTIME_DATA,	58 * 1024,	4 * 1024,		0 },
	{ SMEM_USER_RAW_FORCE_ASSERT,	62 * 1024,	1 * 1024,		0 },
	{ SMEM_USER_RAW_DBM,		64 * 1024 - CCCI_SMEM_DBM_TOTAL,
					CCCI_SMEM_DBM_TOTAL,			0 },
	{ SMEM_USER_CCISM_SCP,		64 * 1024,	32 * 1024,		0 },
	{ SMEM_USER_RAW_CCB_CTRL,	96 * 1024,	4 * 1024,		SMF_NCLR_FIRST },
	{ SMEM_USER_RAW_NETD,		100 * 1024,	4 * 1024,		0 },
	{ SMEM_USER_RAW_USB,		104 * 1024,	4 * 1024,		0 },
	{ SMEM_USER_RAW_AUDIO,		108 * 1024,	52 * 1024,		SMF_NCLR_FIRST },
	{ SMEM_USER_CCISM_MCU,		160 * 1024,	(720 + 1) * 1024,	0 },
	{ SMEM_USER_CCISM_MCU_EXP,	881 * 1024,	(120 + 1) * 1024,	0 },
};

static const struct ccci_smem_template md6293_c_template[] = {
	{ SMEM_USER_CCB_DHL,		0,			CCB_CACHE_MIN_SIZE, 0 },
	{ SMEM_USER_CCB_MD_MONITOR,	0,			CCB_CACHE_MIN_SIZE, 0 },
	{ SMEM_USER_CCB_META,		0,			CCB_CACHE_MIN_SIZE, 0 },
	{ SMEM_USER_RAW_DHL,		CCB_CACHE_MIN_SIZE,	0,		    0 },
	{ SMEM_USER_RAW_MDM,		CCB_CACHE_MIN_SIZE,	0,		    0 },
};

static const char *md_state_name(enum ccci_md_state state)
{
	switch (state) {
	case MD_STATE_GATED:
		return "gated";
	case MD_STATE_BOOT_WAIT_HS1:
		return "boot_wait_hs1";
	case MD_STATE_BOOT_WAIT_HS2:
		return "boot_wait_hs2";
	case MD_STATE_READY:
		return "ready";
	case MD_STATE_EXCEPTION:
		return "exception";
	default:
		return "unknown";
	}
}

static void *mtk_ccci_map_wc(phys_addr_t phys, size_t size,
			     struct page ***pages_out)
{
	unsigned long nr_pages = PAGE_ALIGN(size) >> PAGE_SHIFT;
	struct page **pages;
	void *va;
	unsigned long i;

	if (!pfn_valid(__phys_to_pfn(phys))) {
		*pages_out = NULL;
		return (__force void *)ioremap_wc(phys, size);
	}

	pages = kvcalloc(nr_pages, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return NULL;

	for (i = 0; i < nr_pages; i++)
		pages[i] = phys_to_page(phys + (i << PAGE_SHIFT));

	va = vmap(pages, nr_pages, VM_MAP, pgprot_writecombine(PAGE_KERNEL));
	if (!va) {
		kvfree(pages);
		return NULL;
	}

	*pages_out = pages;
	return va;
}

static void mtk_ccci_unmap_wc(void *va, struct page **pages)
{
	if (!va)
		return;
	if (pages) {
		vunmap(va);
		kvfree(pages);
	} else {
		iounmap((void __iomem *)va);
	}
}

static int find_lk_tag(struct mtk_ccci *md, const char *name,
		       void *out_buf, size_t max_len)
{
	const u8 *base = md->tag_vir;
	u32 offset = 0;
	int iter;

	if (!base)
		return -ENODEV;

	for (iter = 0; iter < 64; iter++) {
		const struct ccci_tag_v2 *tag;
		size_t copy_len;

		if (offset + sizeof(*tag) > md->tag_size)
			break;
		tag = (const struct ccci_tag_v2 *)(base + offset);
		if (!tag->tag_name[0] || (u8)tag->tag_name[0] == 0xff)
			break;

		if (!strncmp(tag->tag_name, name, CCCI_TAG_NAME_LEN_V2)) {
			if (tag->data_offset + tag->data_size > md->tag_size)
				return -EOVERFLOW;
			copy_len = min_t(size_t, max_len, tag->data_size);
			memcpy(out_buf, base + tag->data_offset, copy_len);
			return copy_len;
		}

		if (!tag->next_tag_offset || tag->next_tag_offset <= offset ||
		    tag->next_tag_offset >= md->tag_size)
			break;
		offset = tag->next_tag_offset;
	}

	return -ENOENT;
}

struct ccci_smem_region *mtk_ccci_get_smem(struct mtk_ccci *md,
					   enum ccci_smem_user_id id)
{
	int i;

	for (i = 0; i < md->num_nc_regions; i++) {
		if (md->nc_regions[i].id == id)
			return &md->nc_regions[i];
	}
	for (i = 0; i < md->num_c_regions; i++) {
		if (md->c_regions[i].id == id)
			return &md->c_regions[i];
	}
	return NULL;
}

static int mtk_ccci_parse_smem(struct mtk_ccci *md)
{
	struct ccci_tag_md_info md_inf[4];
	struct ccci_tag_smem_layout sl;
	struct ccci_tag_ccb_info ccb;
	u32 cache_off = 0x0e000000;
	int ret, i;

	/* 1. Bank0 (MD ROM + RAM) via hdr_tbl_inf (or md_inf) */
	memset(md_inf, 0, sizeof(md_inf));
	ret = find_lk_tag(md, "hdr_tbl_inf", md_inf, sizeof(md_inf));
	if (ret < (int)sizeof(struct ccci_tag_md_info))
		ret = find_lk_tag(md, "md_inf", md_inf, sizeof(md_inf));
	if (ret >= (int)sizeof(struct ccci_tag_md_info)) {
		int cnt = ret / sizeof(struct ccci_tag_md_info);

		for (i = 0; i < cnt; i++) {
			if (md_inf[i].md_id == 0) {
				md->bank0_ap_phy = md_inf[i].base_addr;
				md->bank0_size = md_inf[i].size;
				md->md_load_type = md_inf[i].md_type;
				break;
			}
		}
	}
	if (!md->bank0_ap_phy) {
		md->bank0_ap_phy = 0x8c000000;
		md->bank0_size = 0x08000000;
	}

	/* 2. Non-cacheable SMEM */
	memset(&sl, 0, sizeof(sl));
	ret = find_lk_tag(md, "smem_layout", &sl, sizeof(sl));
	if (ret != sizeof(sl)) {
		dev_err(md->dev, "smem_layout tag missing (%d)\n", ret);
		return -EINVAL;
	}

	md->nc_ap_phy = sl.base_addr + sl.ap_md1_smem_offset;
	md->nc_size = sl.ap_md1_smem_size + sl.md1_md3_smem_size;
	md->nc_md_phy = 0x40000000 +
			(u32)(md->nc_ap_phy - round_down(md->nc_ap_phy, 0x02000000ULL));

	md->nc_ap_vir = mtk_ccci_map_wc(md->nc_ap_phy, md->nc_size, &md->nc_pages);
	if (!md->nc_ap_vir)
		return -ENOMEM;

	md->num_nc_regions = ARRAY_SIZE(md6293_nc_template);
	for (i = 0; i < md->num_nc_regions; i++) {
		struct ccci_smem_region *r = &md->nc_regions[i];

		r->id = md6293_nc_template[i].id;
		r->offset = md6293_nc_template[i].offset;
		r->size = md6293_nc_template[i].size;
		r->flags = md6293_nc_template[i].flags;
		r->ap_phy = md->nc_ap_phy + r->offset;
		r->ap_vir = (u8 *)md->nc_ap_vir + r->offset;
		r->md_phy = md->nc_md_phy + r->offset;
	}

	/* 3. Cacheable SMEM (MT6771 uses ccb_info + md1_smem_cahce_offset=0x0e000000) */
	if (find_lk_tag(md, "md1_smem_cahce_offset", &cache_off, sizeof(cache_off)) !=
	    sizeof(cache_off))
		cache_off = 0x0e000000;
	md->c_cache_offset = cache_off;

	memset(&ccb, 0, sizeof(ccb));
	ret = find_lk_tag(md, "ccb_info", &ccb, sizeof(ccb));
	if (ret == sizeof(ccb) && ccb.addr && ccb.size) {
		md->c_ap_phy = ccb.addr;
		md->c_size = ccb.size;
		md->c_md_phy = 0x40000000 + cache_off +
			       (u32)(md->c_ap_phy - round_down(md->c_ap_phy, 0x00100000ULL));

		md->c_ap_vir = mtk_ccci_map_wc(md->c_ap_phy, md->c_size, &md->c_pages);
		if (!md->c_ap_vir)
			return -ENOMEM;

		md->num_c_regions = ARRAY_SIZE(md6293_c_template);
		for (i = 0; i < md->num_c_regions; i++) {
			struct ccci_smem_region *r = &md->c_regions[i];

			r->id = md6293_c_template[i].id;
			r->offset = md6293_c_template[i].offset;
			r->size = md6293_c_template[i].size;
			r->flags = md6293_c_template[i].flags;
			if (r->id == SMEM_USER_RAW_DHL || r->id == SMEM_USER_RAW_MDM)
				r->size = (md->c_size > CCB_CACHE_MIN_SIZE) ?
					  (md->c_size - CCB_CACHE_MIN_SIZE) : 0;
			else if (md->c_size < CCB_CACHE_MIN_SIZE)
				r->size = 0;
			r->ap_phy = md->c_ap_phy + r->offset;
			r->ap_vir = (u8 *)md->c_ap_vir + r->offset;
			r->md_phy = md->c_md_phy + r->offset;
		}
	}

	/* LTE (FDD+TDD) + WCDMA + TDS-CDMA + GSM (no NR on MT6771) */
	md->rat_bitmap = BIT(5) | BIT(4) | BIT(3) | BIT(1) | BIT(0);

	dev_info(md->dev,
		 "SMEM: bank0=%pa(0x%x type=%u) nc=%pa->0x%x(0x%x) c=%pa->0x%x(0x%x)\n",
		 &md->bank0_ap_phy, md->bank0_size, md->md_load_type,
		 &md->nc_ap_phy, md->nc_md_phy, md->nc_size,
		 &md->c_ap_phy, md->c_md_phy, md->c_size);

	return 0;
}

static void mtk_ccci_init_dbm_guards(struct mtk_ccci *md)
{
	struct ccci_smem_region *dbm = mtk_ccci_get_smem(md, SMEM_USER_RAW_DBM);
	u32 *addr;
	int i;

	if (!dbm || !dbm->ap_vir || dbm->size < CCCI_SMEM_DBM_TOTAL)
		return;

	addr = dbm->ap_vir;
	addr[0] = 0x44444444;
	addr[1] = 0x44444444;
	for (i = 2; i < (CCCI_SMEM_SIZE_DBM / 4) + 2; i++)
		addr[i] = 0x00000000;
	addr[i++] = 0x44444444;
	addr[i++] = 0x44444444;
}

static void mtk_ccci_clear_smem(struct mtk_ccci *md, bool first_boot)
{
	int i;

	if (!first_boot)
		return;

	for (i = 0; i < md->num_nc_regions; i++) {
		struct ccci_smem_region *r = &md->nc_regions[i];

		if (!(r->flags & SMF_NCLR_FIRST) && r->size && r->ap_vir)
			memset(r->ap_vir, 0, r->size);
	}

	for (i = 0; i < md->num_c_regions; i++) {
		struct ccci_smem_region *r = &md->c_regions[i];

		if (!(r->flags & SMF_NCLR_FIRST) && r->size && r->ap_vir)
			memset(r->ap_vir, 0, r->size);
	}

	mtk_ccci_init_dbm_guards(md);
}

static void mtk_ccci_dump_exc_smem(struct mtk_ccci *md)
{
	struct ccci_smem_region *mdss = mtk_ccci_get_smem(md, SMEM_USER_RAW_MDSS_DBG);
	struct ccci_smem_region *mdccci = mtk_ccci_get_smem(md, SMEM_USER_RAW_MDCCCI_DBG);

	if (mdss && mdss->ap_vir)
		print_hex_dump(KERN_ERR, "MDSS_DBG: ", DUMP_PREFIX_OFFSET,
			       16, 4, mdss->ap_vir, min_t(size_t, mdss->size, 256), true);
	if (mdccci && mdccci->ap_vir)
		print_hex_dump(KERN_ERR, "MDCCCI_DBG: ", DUMP_PREFIX_OFFSET,
			       16, 4, mdccci->ap_vir, min_t(size_t, mdccci->size, 128), true);
}

static void mtk_ccci_pmic_vmodem_check(struct mtk_ccci *md, bool boost)
{
	struct device *rdev;
	struct regmap *rm;
	unsigned int con0 = 0, cfg0 = 0, cfg1 = 0, open = 0, opcfg = 0;
	unsigned int dbg0 = 0, dbg1 = 0, elr0 = 0, vrf18 = 0, vrf12 = 0;
	unsigned int dcxo = 0, vrf18_op = 0, vrf18_c1 = 0, vrf12_op = 0, vrf12_c1 = 0;

	rdev = bus_find_device_by_name(&platform_bus_type, NULL, "mt6358-regulator");
	if (!rdev)
		return;

	rm = (rdev->parent && rdev->parent->parent) ?
		dev_get_regmap(rdev->parent->parent, NULL) : NULL;
	put_device(rdev);
	if (!rm)
		return;

	regmap_read(rm, MT6358_BUCK_VMODEM_CON0, &con0);
	regmap_read(rm, 0x158c, &cfg0);
	regmap_read(rm, 0x158e, &cfg1);
	regmap_read(rm, 0x1590, &open);
	regmap_read(rm, 0x1596, &opcfg);
	regmap_read(rm, MT6358_BUCK_VMODEM_DBG0, &dbg0);
	regmap_read(rm, MT6358_BUCK_VMODEM_DBG1, &dbg1);
	regmap_read(rm, MT6358_BUCK_VMODEM_ELR0, &elr0);
	regmap_read(rm, MT6358_LDO_VRF18_CON0, &vrf18);
	regmap_read(rm, MT6358_LDO_VRF18_CON1, &vrf18_c1);
	regmap_read(rm, 0x1c1e, &vrf18_op);
	regmap_read(rm, MT6358_LDO_VRF12_CON0, &vrf12);
	regmap_read(rm, MT6358_LDO_VRF12_CON1, &vrf12_c1);
	regmap_read(rm, 0x1c32, &vrf12_op);
	regmap_read(rm, 0x0788, &dcxo);

	dev_info(md->dev,
		 "PMIC: VMODEM CON0=%04x CFG=%04x/%04x OPEN=%04x/%04x DBG0=%04x(%u uV) DBG1=%04x ELR0=%04x\n",
		 con0, cfg0, cfg1, open, opcfg,
		 dbg0, 500000 + (dbg0 & 0x7f) * 6250, dbg1, elr0);
	dev_info(md->dev,
		 "PMIC: DCXO=%04x VRF18=%04x/%04x(op=%04x) VRF12=%04x/%04x(op=%04x)\n",
		 dcxo, vrf18, vrf18_c1, vrf18_op, vrf12, vrf12_c1, vrf12_op);

	if (boost && (elr0 & 0x7f) < 0x30) {
		regmap_update_bits(rm, MT6358_BUCK_VMODEM_ELR0, 0x7f, 0x30);
		regmap_update_bits(rm, MT6358_BUCK_VMODEM_CON0, BIT(0), BIT(0));
		udelay(500);
		regmap_read(rm, MT6358_BUCK_VMODEM_DBG0, &dbg0);
		regmap_read(rm, MT6358_BUCK_VMODEM_ELR0, &elr0);
		dev_info(md->dev,
			 "PMIC: VMODEM boosted -> DBG0=0x%04x(%u uV) ELR0=0x%04x\n",
			 dbg0, 500000 + (dbg0 & 0x7f) * 6250, elr0);
	}
}

static void mtk_ccci_vmodem_guard_hs2(struct mtk_ccci *md)
{
	struct device *rdev;
	struct regmap *rm = NULL;
	int i, boosts = 0;

	rdev = bus_find_device_by_name(&platform_bus_type, NULL, "mt6358-regulator");
	if (!rdev)
		return;
	rm = (rdev->parent && rdev->parent->parent) ?
		dev_get_regmap(rdev->parent->parent, NULL) : NULL;
	put_device(rdev);
	if (!rm)
		return;

	for (i = 0; i < 200 && md->state == MD_STATE_BOOT_WAIT_HS2; i++) {
		unsigned int elr0 = 0;

		regmap_read(rm, MT6358_BUCK_VMODEM_ELR0, &elr0);
		if ((elr0 & 0x7f) < 0x30) {
			regmap_update_bits(rm, MT6358_BUCK_VMODEM_ELR0, 0x7f, 0x30);
			boosts++;
		}
		msleep(5);
	}
	if (boosts)
		dev_info(md->dev, "VMODEM guard restored 800mV (%d times during HS2)\n",
			 boosts);
}

static void mtk_ccci_dump_pcmon(struct mtk_ccci *md)
{
	void __iomem *pcmon, *sleep_md;
	u32 dbg_sys;

	sleep_md = ioremap(0x1000F000, 0x100);
	if (sleep_md) {
		dev_info(md->dev,
			 "SLEEP_REG_MD CMD16..19: %08x %08x %08x %08x | CMD20..23: %08x %08x %08x %08x\n",
			 readl(sleep_md + 0x00), readl(sleep_md + 0x04),
			 readl(sleep_md + 0x08), readl(sleep_md + 0x0c),
			 readl(sleep_md + 0x10), readl(sleep_md + 0x14),
			 readl(sleep_md + 0x18), readl(sleep_md + 0x1c));
		dev_info(md->dev,
			 "SLEEP_REG_MD RSV0..7: %08x %08x %08x %08x | %08x %08x %08x %08x\n",
			 readl(sleep_md + 0x20), readl(sleep_md + 0x24),
			 readl(sleep_md + 0x28), readl(sleep_md + 0x2c),
			 readl(sleep_md + 0x30), readl(sleep_md + 0x34),
			 readl(sleep_md + 0x38), readl(sleep_md + 0x3c));
		iounmap(sleep_md);
	}
	dev_info(md->dev,
		 "SPM: R13=%08x MDSRC_REQ=%08x SW_FLAG=%08x DVFS0..3=%08x %08x %08x %08x\n",
		 readl(md->spm + 0x134), readl(md->spm + 0x430),
		 readl(md->spm + 0x600), readl(md->spm + 0x710),
		 readl(md->spm + 0x714), readl(md->spm + 0x718),
		 readl(md->spm + 0x71c));

	if (!md->md_powered)
		return;

	writel(0x1, md->spm + 0x430);
	udelay(1000);
	dbg_sys = readl(md->spm + 0x430);
	dev_info(md->dev, "PCMON: md_dbg_sys=0x%x\n", dbg_sys);

	pcmon = ioremap(0x0D0D9000, 0x1000);
	if (!pcmon)
		return;

	writel(0x22, pcmon + 0x800);
	dev_info(md->dev,
		 "PCMON core0: %08x %08x %08x %08x | %08x %08x %08x %08x\n",
		 readl(pcmon + 0x00), readl(pcmon + 0x04),
		 readl(pcmon + 0x08), readl(pcmon + 0x0c),
		 readl(pcmon + 0x10), readl(pcmon + 0x14),
		 readl(pcmon + 0x18), readl(pcmon + 0x1c));
	dev_info(md->dev,
		 "PCMON core1: %08x %08x %08x %08x | %08x %08x %08x %08x\n",
		 readl(pcmon + 0x400), readl(pcmon + 0x404),
		 readl(pcmon + 0x408), readl(pcmon + 0x40c),
		 readl(pcmon + 0x410), readl(pcmon + 0x414),
		 readl(pcmon + 0x418), readl(pcmon + 0x41c));
	dev_info(md->dev,
		 "PCMON common: %08x %08x %08x %08x | %08x %08x\n",
		 readl(pcmon + 0x800), readl(pcmon + 0x804),
		 readl(pcmon + 0x808), readl(pcmon + 0x80c),
		 readl(pcmon + 0x900), readl(pcmon + 0xa00));
	writel(0x11, pcmon + 0x800);
	readl(pcmon + 0x800);
	iounmap(pcmon);
}

void mtk_ccci_dump_status(struct mtk_ccci *md, const char *reason)
{
	dev_info(md->dev, "=== MD status dump (%s, state=%s) ===\n",
		 reason, md_state_name(md->state));
	mtk_ccci_pmic_vmodem_check(md, false);
	if (md->md1_cfg)
		dev_info(md->dev, "MD1_CFG_BOOT_STATS0=0x%08x STATS1=0x%08x\n",
			 readl(md->md1_cfg + 0x300), readl(md->md1_cfg + 0x304));
	dev_info(md->dev, "SPM: PWR_STA=0x%08x 2ND=0x%08x MD1_CON=0x%08x EXTRA=0x%08x\n",
		 readl(md->spm + SPM_PWR_STATUS), readl(md->spm + SPM_PWR_STATUS_2ND),
		 readl(md->spm + SPM_MD1_PWR_CON), readl(md->spm + SPM_MD_EXTRA_PWR_CON));
	dev_info(md->dev, "INFRA: PROT0_STA1=0x%08x PROT1_STA1=0x%08x DUMMY=0x%08x SRCCLKENA=0x%08x\n",
		 readl(md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_STA1),
		 readl(md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_STA1_1),
		 readl(md->infracfg_ao + INFRA_AP2MD_DUMMY_REG),
		 readl(md->infracfg_ao + INFRA_AO_MD_SRCCLKENA));
	{
		void __iomem *gpio = ioremap(0x10005000, 0x600);

		if (gpio) {
			dev_info(md->dev, "GPIO_SIM: DIN1=%08x MODE4(32-39)=%08x MODE5(40-47)=%08x\n",
				 readl(gpio + 0x210), readl(gpio + 0x340),
				 readl(gpio + 0x350));
			iounmap(gpio);
		}
	}
	mtk_ccci_ccif_dump_regs(md);
	if (md->state == MD_STATE_EXCEPTION || !strcmp(reason, "sysfs") ||
	    !strcmp(reason, "hs1_timeout")) {
		mtk_ccci_dump_pcmon(md);
		mtk_ccci_dump_exc_smem(md);
	}
}

static void append_rt_feature(u8 **cursor, u8 *end,
			      const struct ccci_runtime_feature *feat,
			      const void *data)
{
	size_t need = sizeof(*feat) + (data ? feat->data_len : 0);

	if (*cursor + need > end)
		return;

	memcpy(*cursor, feat, sizeof(*feat));
	*cursor += sizeof(*feat);
	if (data && feat->data_len) {
		memcpy(*cursor, data, feat->data_len);
		*cursor += feat->data_len;
	}
}

static void set_ap_feature_mask(struct ccci_feature_support *ap)
{
	ap[RT_BOOT_INFO].support_mask			= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_EXCEPTION_SHARE_MEMORY].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_CCIF_SHARE_MEMORY].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_CCISM_SHARE_MEMORY].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_CCISM_SHARE_MEMORY_EXP].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MD_CONSYS_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_CCB_SHARE_MEMORY].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_DHL_RAW_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_LWA_SHARE_MEMORY].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_DT_NETD_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_DT_USB_SHARE_MEMORY].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_AUDIO_RAW_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MISC_INFO_HIF_DMA_REMAP].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MULTI_MD_MPU].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_RTC_32K_LESS].support_mask	= CCCI_FEATURE_OPTIONAL_SUPPORT;
	ap[RT_MISC_INFO_RANDOM_SEED_NUM].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_GPS_COCLOCK].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_SBP_ID].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_CCCI].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_CLIB_TIME].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_C2K].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MD_IMAGE_START_MEMORY].support_mask	= CCCI_FEATURE_OPTIONAL_SUPPORT;
	ap[RT_EE_AFTER_EPOF].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_AP_CCMNI_MTU].support_mask		= CCCI_FEATURE_MUST_SUPPORT;

	ap[RT_SMART_LOGGING_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MD1MD3_SHARE_MEMORY].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MD_PHY_CAPTURE].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MD_USIP_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MD_MTEE_SHARE_MEMORY_ENABLE].support_mask	= CCCI_FEATURE_OPTIONAL_SUPPORT;
	ap[RT_MD_POS_SHARE_MEMORY].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_UDC_RAW_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MD_WIFI_PROXY_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_NVRAM_CACHE_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_SECURITY_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MISC_INFO_CUSTOMER_VAL].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MISC_INFO_C2K_MEID].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MD_MEM_AP_VIEW_INF].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
}

static void fill_shm_rt(struct mtk_ccci *md, enum ccci_smem_user_id id,
			struct ccci_runtime_feature *feat,
			struct ccci_runtime_share_memory *shm)
{
	struct ccci_smem_region *r = mtk_ccci_get_smem(md, id);

	feat->data_len = sizeof(*shm);
	shm->addr = r ? r->md_phy : 0;
	shm->size = r ? r->size : 0;
}

static void send_hs2_sram(struct mtk_ccci *md)
{
	struct ccci_smem_region *rt_reg = mtk_ccci_get_smem(md, SMEM_USER_RAW_RUNTIME_DATA);
	struct ccci_header up_hdr;
	size_t up_off = offsetof(struct ccif_sram_layout, up_header);
	size_t data_off = offsetof(struct ccif_sram_layout, ap_rt_data);
	const u32 *words;
	size_t i, payload_size;

	if (!rt_reg)
		return;

	memset(&up_hdr, 0, sizeof(up_hdr));
	up_hdr.channel = CCCI_CONTROL_TX;
	up_hdr.reserved = MD_INIT_CHK_ID;

	if (md->multi_md_mpu_support) {
		struct ap_query_md_feature_v2_1 ap_v2_1;

		memset(&ap_v2_1, 0, sizeof(ap_v2_1));
		ap_v2_1.head_pattern = AP_FEATURE_QUERY_PATTERN;
		ap_v2_1.share_memory_support = 2; /* MULTI_MD_MPU_SUPPORT */
		ap_v2_1.ap_runtime_data_addr = rt_reg->md_phy;
		ap_v2_1.ap_runtime_data_size = CCCI_SMEM_SIZE_RUNTIME_AP;
		ap_v2_1.md_runtime_data_addr = rt_reg->md_phy + CCCI_SMEM_SIZE_RUNTIME_AP;
		ap_v2_1.md_runtime_data_size = CCCI_SMEM_SIZE_RUNTIME_MD;
		ap_v2_1.noncached_mpu_start_addr = md->nc_md_phy;
		ap_v2_1.noncached_mpu_total_size = md->nc_size;
		ap_v2_1.cached_mpu_start_addr = md->c_md_phy;
		ap_v2_1.cached_mpu_total_size = md->c_size;
		ap_v2_1.feature_set[1].support_mask = 0;
		ap_v2_1.feature_set[1].version = 1;
		ap_v2_1.tail_pattern = AP_FEATURE_QUERY_PATTERN;

		payload_size = sizeof(ap_v2_1);
		up_hdr.data[1] = sizeof(up_hdr) + payload_size;

		words = (const u32 *)&up_hdr;
		for (i = 0; i < sizeof(up_hdr) / 4; i++)
			writel(words[i], md->ap_ccif_base + APCCIF_CHDATA + up_off + i * 4);

		words = (const u32 *)&ap_v2_1;
		for (i = 0; i < payload_size / 4; i++)
			writel(words[i], md->ap_ccif_base + APCCIF_CHDATA + data_off + i * 4);
	} else {
		struct ap_query_md_feature ap_v2;

		memset(&ap_v2, 0, sizeof(ap_v2));
		ap_v2.head_pattern = AP_FEATURE_QUERY_PATTERN;
		ap_v2.share_memory_support = 1; /* INTERNAL_MODEM */
		ap_v2.ap_runtime_data_addr = rt_reg->md_phy;
		ap_v2.ap_runtime_data_size = CCCI_SMEM_SIZE_RUNTIME_AP;
		ap_v2.md_runtime_data_addr = rt_reg->md_phy + CCCI_SMEM_SIZE_RUNTIME_AP;
		ap_v2.md_runtime_data_size = CCCI_SMEM_SIZE_RUNTIME_MD;
		ap_v2.set_md_mpu_start_addr = md->nc_md_phy;
		ap_v2.set_md_mpu_total_size = md->nc_size;
		ap_v2.feature_set[1].support_mask = 0;
		ap_v2.feature_set[1].version = 1;
		ap_v2.tail_pattern = AP_FEATURE_QUERY_PATTERN;

		payload_size = sizeof(ap_v2);
		up_hdr.data[1] = sizeof(up_hdr) + payload_size;

		words = (const u32 *)&up_hdr;
		for (i = 0; i < sizeof(up_hdr) / 4; i++)
			writel(words[i], md->ap_ccif_base + APCCIF_CHDATA + up_off + i * 4);

		words = (const u32 *)&ap_v2;
		for (i = 0; i < payload_size / 4; i++)
			writel(words[i], md->ap_ccif_base + APCCIF_CHDATA + data_off + i * 4);
	}

	wmb();
	mtk_ccci_ccif_send_ch(md, H2D_SRAM);
	dev_info(md->dev, "HS2 sent via H2D_SRAM (multi_mpu=%d rt_md_phy=0x%x)\n",
		 md->multi_md_mpu_support, rt_reg->md_phy);
}

void mtk_ccci_handle_hs1(struct mtk_ccci *md, const struct ccci_header *hdr,
			 const struct md_query_ap_feature *md_feat)
{
	struct ccci_smem_region *rt_reg = mtk_ccci_get_smem(md, SMEM_USER_RAW_RUNTIME_DATA);
	struct ccci_feature_support ap_feat[CCCI_FEATURE_COUNT];
	u8 *cursor, *end;
	int i;

	if (md_feat->head_pattern != MD_FEATURE_QUERY_PATTERN ||
	    md_feat->tail_pattern != MD_FEATURE_QUERY_PATTERN) {
		dev_err(md->dev, "HS1 bad feature query pattern 0x%x / 0x%x\n",
			md_feat->head_pattern, md_feat->tail_pattern);
		return;
	}

	if (!rt_reg || !rt_reg->ap_vir)
		return;

	md->state = MD_STATE_BOOT_WAIT_HS2;
	md->multi_md_mpu_support = false;

	memset(ap_feat, 0, sizeof(ap_feat));
	set_ap_feature_mask(ap_feat);

	memset(rt_reg->ap_vir, 0, CCCI_SMEM_SIZE_RUNTIME_AP);
	cursor = rt_reg->ap_vir;
	end = cursor + CCCI_SMEM_SIZE_RUNTIME_AP;

	for (i = 0; i < CCCI_FEATURE_COUNT; i++) {
		struct ccci_runtime_feature rf;
		struct ccci_runtime_share_memory shm;
		struct ccci_misc_info_element misc;
		struct ccci_feature_support mf = md_feat->feature_set[i];

		memset(&rf, 0, sizeof(rf));
		memset(&shm, 0, sizeof(shm));
		memset(&misc, 0, sizeof(misc));
		rf.feature_id = i;

		if (mf.support_mask != CCCI_FEATURE_NOT_EXIST)
			dev_info(md->dev, "HS1 feat[%d]: md_mask=%u md_ver=%u ap_mask=%u\n",
				 i, mf.support_mask, mf.version, ap_feat[i].support_mask);

		if (mf.support_mask == CCCI_FEATURE_MUST_SUPPORT &&
		    ap_feat[i].support_mask < CCCI_FEATURE_MUST_SUPPORT) {
			dev_err(md->dev, "HS1 MD requires unsupported feature %d!\n", i);
			return;
		}

		if (mf.support_mask == CCCI_FEATURE_NOT_EXIST ||
		    mf.support_mask == CCCI_FEATURE_MUST_SUPPORT) {
			rf.support_info = mf;
		} else if (mf.support_mask == CCCI_FEATURE_OPTIONAL_SUPPORT) {
			if (mf.version == ap_feat[i].version &&
			    ap_feat[i].support_mask >= CCCI_FEATURE_MUST_SUPPORT) {
				rf.support_info.support_mask = CCCI_FEATURE_MUST_SUPPORT;
				rf.support_info.version = ap_feat[i].version;
			} else {
				rf.support_info.support_mask = CCCI_FEATURE_NOT_SUPPORT;
				rf.support_info.version = ap_feat[i].version;
			}
		} else if (mf.support_mask == CCCI_FEATURE_SUPPORT_BACKWARD_COMPAT) {
			if (mf.version >= ap_feat[i].version &&
			    ap_feat[i].support_mask >= CCCI_FEATURE_MUST_SUPPORT) {
				rf.support_info.support_mask = CCCI_FEATURE_MUST_SUPPORT;
				rf.support_info.version = ap_feat[i].version;
			} else {
				rf.support_info.support_mask = CCCI_FEATURE_NOT_SUPPORT;
				rf.support_info.version = ap_feat[i].version;
			}
		}

		if (rf.support_info.support_mask != CCCI_FEATURE_MUST_SUPPORT) {
			rf.data_len = 0;
			append_rt_feature(&cursor, end, &rf, NULL);
			continue;
		}

		switch (i) {
		case RT_BOOT_INFO: {
			struct ccci_runtime_boot_info bi = {
				.boot_channel = CCCI_CONTROL_RX,
				.booting_start_id = NORMAL_BOOT_ID,
				.boot_attributes = 0,
				.boot_ready_id = 0,
			};

			rf.data_len = sizeof(bi);
			append_rt_feature(&cursor, end, &rf, &bi);
			break;
		}
		case RT_EXCEPTION_SHARE_MEMORY: {
			struct ccci_smem_region *r = mtk_ccci_get_smem(md, SMEM_USER_RAW_MDCCCI_DBG);

			rf.data_len = sizeof(shm);
			shm.addr = r ? r->md_phy : 0;
			shm.size = CCCI_EE_SMEM_TOTAL_SIZE;
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		}
		case RT_CCIF_SHARE_MEMORY:
			fill_shm_rt(md, SMEM_USER_CCISM_MCU, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_CCISM_SHARE_MEMORY:
			fill_shm_rt(md, SMEM_USER_CCISM_SCP, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_CCISM_SHARE_MEMORY_EXP:
			fill_shm_rt(md, SMEM_USER_CCISM_MCU_EXP, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_MULTI_MD_MPU:
			md->multi_md_mpu_support = true;
			rf.data_len = 0;
			append_rt_feature(&cursor, end, &rf, NULL);
			break;
		case RT_MISC_INFO_HIF_DMA_REMAP:
		case RT_MISC_INFO_RTC_32K_LESS:
		case RT_MISC_INFO_GPS_COCLOCK:
		case RT_MISC_INFO_C2K:
		case RT_EE_AFTER_EPOF:
			rf.data_len = sizeof(misc);
			append_rt_feature(&cursor, end, &rf, &misc);
			break;
		case RT_MISC_INFO_RANDOM_SEED_NUM:
			rf.data_len = sizeof(misc);
			get_random_bytes(&misc.feature[0], sizeof(u32));
			append_rt_feature(&cursor, end, &rf, &misc);
			break;
		case RT_MISC_INFO_SBP_ID:
			rf.data_len = sizeof(misc);
			misc.feature[0] = 0;
			misc.feature[1] = md->rat_bitmap;
			append_rt_feature(&cursor, end, &rf, &misc);
			break;
		case RT_MISC_INFO_CCCI:
			rf.data_len = sizeof(misc);
			misc.feature[0] = BIT(0) | BIT(1);
			append_rt_feature(&cursor, end, &rf, &misc);
			break;
		case RT_MISC_INFO_CLIB_TIME: {
			struct timespec64 ts;

			ktime_get_real_ts64(&ts);
			rf.data_len = sizeof(misc);
			misc.feature[0] = lower_32_bits(ts.tv_sec);
			misc.feature[1] = upper_32_bits(ts.tv_sec);
			append_rt_feature(&cursor, end, &rf, &misc);
			break;
		}
		case RT_MD_IMAGE_START_MEMORY:
			rf.data_len = sizeof(shm);
			shm.addr = (u32)md->bank0_ap_phy;
			shm.size = md->bank0_size;
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_AP_CCMNI_MTU: {
			u32 mtu = CCCI_NET_RX_BUF - sizeof(struct ccci_header);

			rf.data_len = sizeof(mtu);
			append_rt_feature(&cursor, end, &rf, &mtu);
			break;
		}
		case RT_MD_MTEE_SHARE_MEMORY_ENABLE: {
			u32 mtee = 0;

			rf.data_len = sizeof(mtee);
			append_rt_feature(&cursor, end, &rf, &mtee);
			break;
		}
		default:
			rf.data_len = 0;
			append_rt_feature(&cursor, end, &rf, NULL);
			break;
		}
	}

	wmb();
	dev_info(md->dev, "HS1 runtime data prepared (%td bytes)\n",
		 cursor - (u8 *)rt_reg->ap_vir);

	complete(&md->hs1_done);
	send_hs2_sram(md);
}

static void handle_control_msg(struct mtk_ccci *md, const struct ccci_header *hdr)
{
	dev_info(md->dev, "CTRL RX: data[0]=0x%08x data[1]=0x%08x resv=0x%08x\n",
		 hdr->data[0], hdr->data[1], hdr->reserved);

	switch (hdr->data[1]) {
	case MD_INIT_START_BOOT:
		if (hdr->reserved != MD_INIT_CHK_ID) {
			md->state = MD_STATE_READY;
			dev_info(md->dev, "MD1 HANDSHAKE COMPLETE -> READY!\n");
			complete(&md->hs2_done);
		}
		break;
	case MD_EX:
	case MD_EX_REC_OK:
	case MD_EX_PASS:
	case CCCI_DRV_VER_ERROR:
		dev_err(md->dev, "MD exception message 0x%x (resv=0x%x)\n",
			hdr->data[1], hdr->reserved);
		md->state = MD_STATE_EXCEPTION;
		mtk_ccci_dump_status(md, "ctrl_ex");
		break;
	default:
		break;
	}
}

static void handle_system_msg(struct mtk_ccci *md, const struct ccci_header *hdr)
{
	struct ccci_header resp = {
		.data = { 0, 0 },
		.channel = CCCI_SYSTEM_TX,
		.reserved = 0,
	};

	dev_info(md->dev, "SYS RX: msg=0x%08x resv=0x%08x\n",
		 hdr->data[1], hdr->reserved);

	switch (hdr->data[1]) {
	case TEST_MSG_ID_MD2AP:
		resp.data[1] = TEST_MSG_ID_AP2MD;
		resp.reserved = hdr->reserved;
		mtk_ccci_ccif_send_pkt(md, 0, &resp, NULL, 0);
		break;
	case TEST_MSG_ID_L1CORE_MD2AP:
		resp.data[1] = TEST_MSG_ID_L1CORE_AP2MD;
		resp.reserved = hdr->reserved;
		mtk_ccci_ccif_send_pkt(md, 0, &resp, NULL, 0);
		break;
	case MD_GET_BATTERY_INFO:
		resp.data[1] = MD_GET_BATTERY_INFO;
		resp.reserved = 4000;
		mtk_ccci_ccif_send_pkt(md, 0, &resp, NULL, 0);
		break;
	default:
		break;
	}
}

void mtk_ccci_handle_rx_packet(struct mtk_ccci *md, u8 qno, struct sk_buff *skb)
{
	struct ccci_header *hdr;

	if (skb->len < sizeof(*hdr)) {
		kfree_skb(skb);
		return;
	}

	hdr = (struct ccci_header *)skb->data;

	switch (hdr->channel) {
	case CCCI_CONTROL_RX:
		handle_control_msg(md, hdr);
		kfree_skb(skb);
		return;
	case CCCI_SYSTEM_RX:
		handle_system_msg(md, hdr);
		kfree_skb(skb);
		return;
	case CCCI_STATUS_RX:
		dev_dbg(md->dev, "STATUS RX: seq=%u resv=0x%x\n",
			hdr->seq_num, hdr->reserved);
		kfree_skb(skb);
		return;
	case CCCI_RPC_RX:
		if (mtk_ccci_rpc_handle(md, skb)) {
			kfree_skb(skb);
			return;
		}
		break;
	default:
		break;
	}

	if (mtk_ccci_char_deliver(md, hdr->channel, skb))
		return;

	dev_dbg(md->dev,
		"Q%u unhandled RX ch=%u len=%u d0=0x%x d1=0x%x resv=0x%x\n",
		qno, hdr->channel, skb->len,
		hdr->data[0], hdr->data[1], hdr->reserved);
	kfree_skb(skb);
}

static irqreturn_t mtk_ccci_wdt_irq(int irq, void *data)
{
	struct mtk_ccci *md = data;

	dev_err(md->dev, "MD1 WDT interrupt fired!\n");
	disable_irq_nosync(md->wdt_irq);
	queue_work(md->wq, &md->wdt_work);
	return IRQ_HANDLED;
}

static void mtk_ccci_wdt_work(struct work_struct *work)
{
	struct mtk_ccci *md = container_of(work, struct mtk_ccci, wdt_work);

	md->state = MD_STATE_EXCEPTION;
	mtk_ccci_dump_status(md, "md_wdt");
}

static int spm_mtcmos_ctrl_md1(struct mtk_ccci *md, bool on)
{
	u32 v;
	int ret;

	/* Unlock SPM writes */
	writel(0x0B160001, md->spm + SPM_POWERON_CONFIG_EN);

	if (on) {
		v = readl(md->spm + SPM_MD1_PWR_CON) & ~SPM_PWR_RST_B;
		writel(v, md->spm + SPM_MD1_PWR_CON);

		v |= SPM_PWR_ON | SPM_PWR_ON_2ND;
		writel(v, md->spm + SPM_MD1_PWR_CON);

		ret = readl_poll_timeout(md->spm + SPM_PWR_STATUS, v,
					 (v & SPM_MD1_PWR_STA_MASK) == SPM_MD1_PWR_STA_MASK,
					 50, 50000);
		if (ret) {
			dev_err(md->dev, "MD1 PWR_STATUS timeout\n");
			return ret;
		}
		ret = readl_poll_timeout(md->spm + SPM_PWR_STATUS_2ND, v,
					 (v & SPM_MD1_PWR_STA_MASK) == SPM_MD1_PWR_STA_MASK,
					 50, 50000);
		if (ret) {
			dev_err(md->dev, "MD1 PWR_STATUS_2ND timeout\n");
			return ret;
		}

		v = readl(md->spm + SPM_MD1_PWR_CON) & ~SPM_MD1_SRAM_PDN;
		writel(v, md->spm + SPM_MD1_PWR_CON);

		writel(readl(md->spm + SPM_MD_SRAM_ISO_CON) | BIT(0),
		       md->spm + SPM_MD_SRAM_ISO_CON);

		v = readl(md->spm + SPM_MD1_PWR_CON);
		v &= ~(SPM_PWR_ISO | SPM_PWR_CLK_DIS);
		writel(v, md->spm + SPM_MD1_PWR_CON);

		v |= SPM_PWR_RST_B;
		writel(v, md->spm + SPM_MD1_PWR_CON);

		writel(readl(md->spm + SPM_MD_EXTRA_PWR_CON) & ~BIT(0),
		       md->spm + SPM_MD_EXTRA_PWR_CON);

		writel(MD1_PROT_STEP2_0_MASK, md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_CLR);
		writel(MD1_PROT_STEP2_1_MASK, md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_1_CLR);
		writel(MD1_PROT_STEP1_0_MASK, md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_CLR);
	} else {
		writel(MD1_PROT_STEP1_0_MASK, md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_SET);
		ret = readl_poll_timeout(md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_STA1, v,
					 (v & MD1_PROT_STEP1_0_MASK) == MD1_PROT_STEP1_0_MASK,
					 50, 50000);
		if (ret)
			dev_warn(md->dev, "MD1 prot step1 timeout (sta=0x%08x)\n", v);

		writel(MD1_PROT_STEP2_0_MASK, md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_SET);
		ret = readl_poll_timeout(md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_STA1, v,
					 (v & MD1_PROT_STEP2_0_MASK) == MD1_PROT_STEP2_0_MASK,
					 50, 50000);
		if (ret)
			dev_warn(md->dev, "MD1 prot step2_0 timeout (sta=0x%08x)\n", v);

		writel(MD1_PROT_STEP2_1_MASK, md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_1_SET);
		ret = readl_poll_timeout(md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_STA1_1, v,
					 (v & MD1_PROT_STEP2_1_MASK) == MD1_PROT_STEP2_1_MASK,
					 50, 50000);
		if (ret)
			dev_warn(md->dev, "MD1 prot step2_1 timeout (sta=0x%08x)\n", v);

		writel(readl(md->spm + SPM_MD_EXTRA_PWR_CON) | BIT(0),
		       md->spm + SPM_MD_EXTRA_PWR_CON);

		v = readl(md->spm + SPM_MD1_PWR_CON) | SPM_PWR_CLK_DIS | SPM_PWR_ISO;
		writel(v, md->spm + SPM_MD1_PWR_CON);

		writel(readl(md->spm + SPM_MD_SRAM_ISO_CON) & ~BIT(0),
		       md->spm + SPM_MD_SRAM_ISO_CON);

		v |= SPM_MD1_SRAM_PDN;
		writel(v, md->spm + SPM_MD1_PWR_CON);

		v &= ~(SPM_PWR_ON | SPM_PWR_ON_2ND);
		writel(v, md->spm + SPM_MD1_PWR_CON);

		readl_poll_timeout(md->spm + SPM_PWR_STATUS, v,
				   !(v & SPM_MD1_PWR_STA_MASK), 50, 50000);
		readl_poll_timeout(md->spm + SPM_PWR_STATUS_2ND, v,
				   !(v & SPM_MD1_PWR_STA_MASK), 50, 50000);
	}

	return 0;
}

static int md1_pre_access_md_reg(struct mtk_ccci *md)
{
	u32 v;
	int ret;

	v = readl(md->infracfg_ao + INFRA_AP2MD_DUMMY_REG) & ~INFRA_AP2MD_DUMMY_BIT;
	writel(v, md->infracfg_ao + INFRA_AP2MD_DUMMY_REG);

	writel(INFRA_MD2PERI_PROT_BIT, md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_1_SET);
	ret = readl_poll_timeout(md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_STA1_1, v,
				 (v & INFRA_MD2PERI_PROT_BIT) == INFRA_MD2PERI_PROT_BIT,
				 50, 50000);
	if (ret)
		dev_err(md->dev, "md2peri set timeout (sta1_1=0x%08x)\n", v);
	return ret;
}

static int md1_post_access_md_reg(struct mtk_ccci *md)
{
	u32 v;
	int ret;

	writel(INFRA_PERI2MD_PROT_BIT, md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_SET);
	ret = readl_poll_timeout(md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_STA1, v,
				 (v & INFRA_PERI2MD_PROT_BIT) == INFRA_PERI2MD_PROT_BIT,
				 50, 50000);
	if (ret)
		dev_err(md->dev, "peri2md set timeout (sta1=0x%08x)\n", v);

	writel(INFRA_MD2PERI_PROT_BIT, md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_1_CLR);
	ret = readl_poll_timeout(md->infracfg_ao + INFRA_TOPAXI_PROTECTEN_STA1_1, v,
				 !(v & INFRA_MD2PERI_PROT_BIT),
				 50, 50000);
	if (ret)
		dev_err(md->dev, "md2peri clr timeout (sta1_1=0x%08x)\n", v);

	v = readl(md->infracfg_ao + INFRA_AP2MD_DUMMY_REG) | INFRA_AP2MD_DUMMY_BIT;
	writel(v, md->infracfg_ao + INFRA_AP2MD_DUMMY_REG);
	return 0;
}

static int md1_pll_init(struct mtk_ccci *md)
{
	u32 v;
	int ret, cnt;

	ret = readl_poll_timeout(md->md_pllmixed + 0x0, v, v != 0, 1000, 500000);
	if (ret) {
		dev_err(md->dev, "md_pllmixed version read 0 timeout\n");
		return ret;
	}
	dev_info(md->dev, "MD1 PLL version=0x%08x\n", v);

	/* Enable clock square1 low-pass filter for 26M quality */
	writel(readl(md->apmixed + 0x0) | 0x2, md->apmixed + 0x0);
	udelay(100);

	writel(0x02020E93, md->md_pllmixed + 0x4);
	writel(0x801713B1, md->md_pllmixed + 0x60);
	writel(0x80171400, md->md_pllmixed + 0x58);
	writel(0x80229E00, md->md_pllmixed + 0x50);
	writel(0x80204E00, md->md_pllmixed + 0x48);
	writel(0x80213C00, md->md_pllmixed + 0x40);

	ret = readl_poll_timeout(md->md_pllmixed + 0xC00, v,
				 !((v >> 14) & 0x1), 50, 500000);
	if (ret) {
		dev_err(md->dev, "md_pllmixed +0xC00 timeout (0x%08x)\n", v);
		return ret;
	}

	writel(readl(md->md_pllmixed + 0x64) & ~0x80U, md->md_pllmixed + 0x64);
	writel(0x04C43100, md->md_pllmixed + 0x104);
	writel(0x00100010, md->md_pllmixed + 0x10);

	for (cnt = 0; cnt < 50; cnt++) {
		v = readl(md->md_pllmixed + 0x10);
		if (v == 0x00100010)
			break;
		if (cnt && (cnt % 5) == 0)
			writel(0x00100010, md->md_pllmixed + 0x10);
		msleep(20);
	}
	if (v != 0x00100010) {
		dev_err(md->dev, "md_pllmixed +0x10 timeout (0x%08x)\n", v);
		return -ETIMEDOUT;
	}

	ret = readl_poll_timeout(md->md_clksw + 0x84, v,
				 (v & 0x8000) == 0x8000, 1000, 500000);
	if (ret) {
		dev_err(md->dev, "md_clksw +0x84 timeout (0x%08x)\n", v);
		return ret;
	}

	writel(readl(md->md_clksw + 0x24) | 0x3, md->md_clksw + 0x24);
	writel(readl(md->md_clksw + 0x24) | 0x058103FC, md->md_clksw + 0x24);
	writel(readl(md->md_clksw + 0x28) | 0x10, md->md_clksw + 0x28);
	writel(0x1, md->md_clksw + 0x20);
	writel(0xFFFF, md->md_pllmixed + 0x314);
	writel(0xFFFF, md->md_pllmixed + 0x318);
	writel(0x62930000, md->md_pllmixed + 0xF00);

	dev_info(md->dev, "MD1 PLL initialized\n");
	return 0;
}

static void mtk_ccci_power_off_md(struct mtk_ccci *md)
{
	u32 v;

	if (!md->md_powered)
		return;

	spm_mtcmos_ctrl_md1(md, false);

	v = readl(md->infracfg_ao + INFRA_AO_MD_SRCCLKENA) & ~0xFFU;
	writel(v, md->infracfg_ao + INFRA_AO_MD_SRCCLKENA);

	v = readl(md->topckgen + 0x0) | BIT(8) | BIT(9);
	writel(v, md->topckgen + 0x0);

	md->md_powered = false;
}

static int mtk_ccci_power_on_md(struct mtk_ccci *md)
{
	u32 v;
	int ret;

	/* Step 1: topckgen CLK_MODE ungate MD1 clocks (bits 8 and 9) */
	v = readl(md->topckgen + 0x0) & ~(BIT(8) | BIT(9));
	writel(v, md->topckgen + 0x0);

	/* Step 2: SPM MTCMOS power on MD1 */
	ret = spm_mtcmos_ctrl_md1(md, true);
	if (ret)
		return ret;
	md->md_powered = true;

	/* Step 3: Permit AP accesses to MD internal registers */
	ret = md1_pre_access_md_reg(md);
	if (ret)
		goto err_off;

	/* Step 4: MD srcclkena */
	v = (readl(md->infracfg_ao + INFRA_AO_MD_SRCCLKENA) & ~0xFFU) | 0x21;
	writel(v, md->infracfg_ao + INFRA_AO_MD_SRCCLKENA);

	/* Step 5: MD1 PLL init */
	ret = md1_pll_init(md);
	if (ret)
		goto err_off;

	/* Step 6: Disable MD WDT */
	writel(MD_RGU_WDT_MODE_KEY, md->md_rgu + MD_RGU_WDT_MODE_OFF);

	return 0;

err_off:
	mtk_ccci_power_off_md(md);
	return ret;
}

static int mtk_ccci_enable_clks(struct mtk_ccci *md)
{
	int i, ret;

	if (md->clks_enabled)
		return 0;

	for (i = 0; i < md->num_clks; i++) {
		ret = clk_prepare_enable(md->clks[i]);
		if (ret) {
			while (--i >= 0)
				clk_disable_unprepare(md->clks[i]);
			return ret;
		}
	}
	md->clks_enabled = true;
	return 0;
}

static void mtk_ccci_disable_clks(struct mtk_ccci *md)
{
	int i;

	if (!md->clks_enabled)
		return;
	for (i = md->num_clks - 1; i >= 0; i--)
		clk_disable_unprepare(md->clks[i]);
	md->clks_enabled = false;
}

static int mtk_ccci_stop_locked(struct mtk_ccci *md)
{
	if (md->state == MD_STATE_GATED && !md->md_powered)
		return 0;

	disable_irq(md->wdt_irq);
	mtk_ccci_ccif_disable_irqs(md);
	mtk_ccci_cldma_stop(md);
	mtk_ccci_char_flush_fs(md);
	mtk_ccci_power_off_md(md);
	mtk_ccci_disable_clks(md);

	md->state = MD_STATE_GATED;
	dev_info(md->dev, "MD1 stopped\n");
	return 0;
}

static int mtk_ccci_start_locked(struct mtk_ccci *md)
{
	int ret;

	if (md->state != MD_STATE_GATED)
		return 0;

	if (md->first_boot) {
		mtk_ccci_clear_smem(md, true);
		ret = mtk_ccci_ccif_ringbuf_init(md);
		if (ret)
			return ret;
		md->first_boot = false;
	}

	ret = mtk_ccci_enable_clks(md);
	if (ret) {
		dev_err(md->dev, "failed to enable CCIF/CLDMA clocks: %d\n", ret);
		return ret;
	}

	mtk_ccci_ccif_reset_queues(md);
	mtk_ccci_ccif_reset_hw(md);

	mtk_ccci_pmic_vmodem_check(md, true);

	ret = mtk_ccci_power_on_md(md);
	if (ret) {
		mtk_ccci_disable_clks(md);
		return ret;
	}

	ret = mtk_ccci_cldma_start(md);
	if (ret) {
		mtk_ccci_power_off_md(md);
		mtk_ccci_disable_clks(md);
		return ret;
	}

	reinit_completion(&md->hs1_done);
	reinit_completion(&md->hs2_done);
	md->state = MD_STATE_BOOT_WAIT_HS1;

	/* Release MD1 CPU reset and restore AP/MD bus direction */
	writel(1, md->md_boot + MD_BOOT_VECTOR_EN_OFF);
	dev_info(md->dev, "MD1 boot vector released (reg=0x%08x)\n",
		 readl(md->md_boot + MD_BOOT_VECTOR_EN_OFF));
	md1_post_access_md_reg(md);

	enable_irq(md->wdt_irq);
	mtk_ccci_ccif_enable_irqs(md);

	if (!wait_for_completion_timeout(&md->hs1_done, msecs_to_jiffies(10000))) {
		dev_err(md->dev, "MD1 HS1 timeout (10s)\n");
		mtk_ccci_dump_status(md, "hs1_timeout");
		return -ETIMEDOUT;
	}

	mtk_ccci_vmodem_guard_hs2(md);

	if (!wait_for_completion_timeout(&md->hs2_done, msecs_to_jiffies(15000))) {
		dev_info(md->dev,
			 "MD1 HS1+HS2 sent; waiting asynchronously for READY (state=%s)\n",
			 md_state_name(md->state));
	}

	return 0;
}

static void mtk_ccci_start_work(struct work_struct *work)
{
	struct mtk_ccci *md = container_of(work, struct mtk_ccci, start_work);

	mutex_lock(&md->state_lock);
	mtk_ccci_start_locked(md);
	mutex_unlock(&md->state_lock);
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct mtk_ccci *md = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", md_state_name(md->state));
}
static DEVICE_ATTR_RO(state);

static ssize_t control_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct mtk_ccci *md = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&md->state_lock);
	if (sysfs_streq(buf, "start")) {
		ret = mtk_ccci_start_locked(md);
	} else if (sysfs_streq(buf, "stop")) {
		ret = mtk_ccci_stop_locked(md);
	} else if (sysfs_streq(buf, "reset")) {
		mtk_ccci_stop_locked(md);
		msleep(100);
		ret = mtk_ccci_start_locked(md);
	} else if (sysfs_streq(buf, "dump")) {
		mtk_ccci_dump_status(md, "sysfs");
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&md->state_lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_WO(control);

static struct attribute *mtk_ccci_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_control.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mtk_ccci);

static int mtk_ccci_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct reserved_mem *rmem;
	struct mtk_ccci *md;
	int i, ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set 40-bit DMA mask\n");

	md = devm_kzalloc(dev, sizeof(*md), GFP_KERNEL);
	if (!md)
		return -ENOMEM;

	md->dev = dev;
	md->first_boot = true;
	md->state = MD_STATE_GATED;
	mutex_init(&md->state_lock);
	init_completion(&md->hs1_done);
	init_completion(&md->hs2_done);
	INIT_WORK(&md->start_work, mtk_ccci_start_work);
	INIT_WORK(&md->wdt_work, mtk_ccci_wdt_work);
	platform_set_drvdata(pdev, md);

	md->topckgen    = devm_ioremap(dev, 0x10000000, 0x1000);
	md->infracfg_ao = devm_ioremap(dev, 0x10001000, 0x1000);
	md->spm         = devm_ioremap(dev, 0x10006000, 0x1000);
	md->apmixed     = devm_ioremap(dev, 0x1000c000, 0x1000);
	md->ap_ccif_base = devm_platform_ioremap_resource_byname(pdev, "ap_ccif0");
	if (IS_ERR(md->ap_ccif_base))
		return PTR_ERR(md->ap_ccif_base);
	md->md_ccif_base = devm_platform_ioremap_resource_byname(pdev, "md_ccif0");
	if (IS_ERR(md->md_ccif_base))
		return PTR_ERR(md->md_ccif_base);
	md->md1_cfg     = devm_ioremap(dev, 0x1020e000, 0x1000);
	md->md_boot     = devm_ioremap(dev, 0x20000000, 0x1000);
	md->md_rgu      = devm_ioremap(dev, 0x200f0000, 0x1000);
	md->md_pllmixed = devm_ioremap(dev, 0x20140000, 0x1000);
	md->md_clksw    = devm_ioremap(dev, 0x20150000, 0x1000);

	if (!md->topckgen || !md->infracfg_ao || !md->spm || !md->apmixed ||
	    !md->md1_cfg || !md->md_boot || !md->md_rgu || !md->md_pllmixed ||
	    !md->md_clksw)
		return -ENOMEM;

	for (i = 0; i < MTK_CCCI_NUM_CLKS; i++) {
		md->clks[i] = of_clk_get(dev->of_node, i);
		if (IS_ERR(md->clks[i])) {
			ret = dev_err_probe(dev, PTR_ERR(md->clks[i]),
					    "failed to get clock %d\n", i);
			goto err_clks;
		}
		md->num_clks++;
	}

	md->ccif_irq0 = platform_get_irq_byname(pdev, "ccif0_irq0");
	if (md->ccif_irq0 < 0) {
		ret = md->ccif_irq0;
		goto err_clks;
	}
	md->ccif_irq1 = platform_get_irq_byname(pdev, "ccif0_irq1");
	if (md->ccif_irq1 < 0) {
		ret = md->ccif_irq1;
		goto err_clks;
	}
	md->wdt_irq = platform_get_irq_byname(pdev, "md1_wdt");
	if (md->wdt_irq < 0) {
		ret = md->wdt_irq;
		goto err_clks;
	}
	md->cldma_irq = platform_get_irq_byname(pdev, "cldma_ap");
	if (md->cldma_irq < 0) {
		ret = md->cldma_irq;
		goto err_clks;
	}

	np = of_find_compatible_node(NULL, NULL, "mediatek,ccci_tag_mem");
	if (!np) {
		ret = -ENODEV;
		goto err_clks;
	}
	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem) {
		ret = -ENODEV;
		goto err_clks;
	}

	md->tag_phy = rmem->base;
	md->tag_size = rmem->size;
	md->tag_vir = memremap(md->tag_phy, md->tag_size, MEMREMAP_WB);
	if (!md->tag_vir) {
		ret = -ENOMEM;
		goto err_clks;
	}

	ret = mtk_ccci_parse_smem(md);
	if (ret)
		goto err_unmap;

	ret = mtk_ccci_ccif_init(md);
	if (ret)
		goto err_unmap;

	irq_set_status_flags(md->wdt_irq, IRQ_NOAUTOEN);
	ret = request_irq(md->wdt_irq, mtk_ccci_wdt_irq, 0, "md1-wdt", md);
	if (ret)
		goto err_ccif;

	ret = mtk_ccci_cldma_init(md);
	if (ret)
		goto err_wdt;

	ret = mtk_ccci_char_init(md);
	if (ret)
		goto err_cldma;

	queue_work(md->wq, &md->start_work);

	dev_info(dev, "MT6771 CCCI modem driver probed (irq0=%d irq1=%d wdt=%d cldma=%d)\n",
		 md->ccif_irq0, md->ccif_irq1, md->wdt_irq, md->cldma_irq);
	return 0;

err_cldma:
	mtk_ccci_cldma_fini(md);
err_wdt:
	free_irq(md->wdt_irq, md);
err_ccif:
	mtk_ccci_ccif_fini(md);
err_unmap:
	mtk_ccci_unmap_wc(md->c_ap_vir, md->c_pages);
	mtk_ccci_unmap_wc(md->nc_ap_vir, md->nc_pages);
	memunmap(md->tag_vir);
err_clks:
	for (i = 0; i < md->num_clks; i++)
		clk_put(md->clks[i]);
	return ret;
}

static void mtk_ccci_remove(struct platform_device *pdev)
{
	struct mtk_ccci *md = platform_get_drvdata(pdev);
	int i;

	cancel_work_sync(&md->start_work);
	cancel_work_sync(&md->exc_work);
	cancel_work_sync(&md->wdt_work);

	mutex_lock(&md->state_lock);
	mtk_ccci_stop_locked(md);
	mutex_unlock(&md->state_lock);

	mtk_ccci_char_fini(md);
	mtk_ccci_cldma_fini(md);
	free_irq(md->wdt_irq, md);
	mtk_ccci_ccif_fini(md);
	mtk_ccci_unmap_wc(md->c_ap_vir, md->c_pages);
	mtk_ccci_unmap_wc(md->nc_ap_vir, md->nc_pages);
	memunmap(md->tag_vir);
	for (i = 0; i < md->num_clks; i++)
		clk_put(md->clks[i]);
}

static const struct of_device_id mtk_ccci_of_match[] = {
	{ .compatible = "mediatek,mt6771-ccci" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_ccci_of_match);

static struct platform_driver mtk_ccci_driver = {
	.probe = mtk_ccci_probe,
	.remove = mtk_ccci_remove,
	.driver = {
		.name = "mtk-ccci",
		.of_match_table = mtk_ccci_of_match,
		.dev_groups = mtk_ccci_groups,
	},
};
module_platform_driver(mtk_ccci_driver);

MODULE_DESCRIPTION("MediaTek MT6771 integrated modem CCCI driver");
MODULE_LICENSE("GPL");
