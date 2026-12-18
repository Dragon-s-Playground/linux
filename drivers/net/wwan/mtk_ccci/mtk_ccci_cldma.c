// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6771 (MD6293) CLDMA packet data-plane driver + ccmni0..ccmni7 netdevs
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/if_arp.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/netdevice.h>
#include <linux/platform_device.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include "mtk_ccci.h"

/* CLDMA MMIO bases & size */
#define CLDMA_AP_AO_PHYS		0x10014000
#define CLDMA_AP_AO_SIZE		0x1000
#define CLDMA_AP_PD_PHYS		0x1021b000
#define CLDMA_AP_PD_SIZE		0x1000

/* INFRACFG_AO reset & wakeup registers */
#define INFRA_RST0_REG_AO		0x0140
#define INFRA_RST1_REG_AO		0x0144
#define CLDMA_AO_RST_MASK		BIT(6)
#define INFRA_RST0_REG_PD		0x0150
#define INFRA_RST1_REG_PD		0x0154
#define CLDMA_PD_RST_MASK		BIT(2)
#define INFRA_CLDMA_CTRL_REG		0x0c00
#define CLDMA_IP_BUSY_MASK		BIT(1)

/* CLDMA AO registers (offset from ao_base) */
#define CLDMA_AP_UL_START_ADDR_BK_0	0x0004
#define CLDMA_AP_UL_START_ADDR_BK_4MSB	0x0014
#define CLDMA_AP_SO_CFG			0x0400
#define CLDMA_AP_SO_START_ADDR_0	0x0404
#define CLDMA_AP_SO_START_ADDR_4MSB	0x040c
#define CLDMA_AP_SO_STATUS		0x0414
#define CLDMA_AP_DL_MTU_SIZE		0x0418
#define CLDMA_AP_L2RIMR0		0x0800
#define CLDMA_AP_L2RIMCR0		0x0804
#define CLDMA_AP_L2RIMSR0		0x0808

/* CLDMA PD registers (offset from pd_base) */
#define CLDMA_AP_UL_START_ADDR_0	0x0000
#define CLDMA_AP_UL_START_ADDR_4MSB	0x0010
#define CLDMA_AP_UL_STATUS		0x0028
#define CLDMA_AP_UL_START_CMD		0x0030
#define CLDMA_AP_UL_RESUME_CMD		0x0034
#define CLDMA_AP_UL_STOP_CMD		0x0038
#define CLDMA_AP_UL_ERROR		0x003c
#define CLDMA_AP_SO_ERROR		0x0400
#define CLDMA_AP_SO_START_CMD		0x0404
#define CLDMA_AP_SO_RESUME_CMD		0x0408
#define CLDMA_AP_SO_STOP_CMD		0x040c
#define CLDMA_AP_L2TISAR0		0x0800
#define CLDMA_AP_L2TIMR0		0x0804
#define CLDMA_AP_L2TIMCR0		0x0808
#define CLDMA_AP_L2TIMSR0		0x080c
#define CLDMA_AP_L3TISAR0		0x0810
#define CLDMA_AP_L3TISAR1		0x0814
#define CLDMA_AP_L3TIMCR0		0x0820
#define CLDMA_AP_L3TIMCR1		0x0824
#define CLDMA_AP_L3TIMSR0		0x0828
#define CLDMA_AP_L3TIMSR1		0x082c
#define CLDMA_AP_L2RISAR0		0x0830
#define CLDMA_AP_L3RISAR0		0x0838
#define CLDMA_AP_L3RISAR1		0x083c
#define CLDMA_AP_L3RIMCR0		0x0848
#define CLDMA_AP_L3RIMCR1		0x084c
#define CLDMA_AP_L3RIMSR0		0x0850
#define CLDMA_AP_L3RIMSR1		0x0854
#define CLDMA_AP_CLDMA_IP_BUSY		0x0860

/* Interrupt bitmasks */
#define CLDMA_Q0_BIT			BIT(0)
#define CLDMA_TX_INT_DONE_Q0		BIT(0)
#define CLDMA_TX_INT_QE_Q0		BIT(4)
#define CLDMA_TX_INT_ERR_Q0		BIT(8)
#define CLDMA_TX_Q0_INT_MASK		(CLDMA_TX_INT_DONE_Q0 | \
					 CLDMA_TX_INT_QE_Q0 | \
					 CLDMA_TX_INT_ERR_Q0)

#define CLDMA_RX_INT_DONE_Q0		BIT(0)
#define CLDMA_RX_INT_QE_Q0		BIT(1)
#define CLDMA_RX_INT_ERR_Q0		BIT(2)
#define CLDMA_RX_Q0_INT_MASK		(CLDMA_RX_INT_DONE_Q0 | \
					 CLDMA_RX_INT_QE_Q0 | \
					 CLDMA_RX_INT_ERR_Q0)

#define CLDMA_TXQ_LEN			256
#define CLDMA_RXQ_LEN			512
#define CLDMA_NET_RX_BUF		(CCCI_MTU + 128)
#define CLDMA_CCMNI_NUM			8

#define CLDMA_GPD_HWO			BIT(0)
#define CLDMA_GPD_IOC			BIT(7)

struct cldma_tgpd {
	u8 gpd_flags;
	u8 non_used;
	u8 msb_byte;	/* [3:0]: data_ptr[35:32], [7:4]: next_gpd[35:32] */
	u8 netif;	/* [4:0]: ccmni interface id */
	__le32 next_gpd_ptr;
	__le32 data_buff_bd_ptr;
	__le16 data_buff_len;
	__le16 psn;
} __packed;

struct cldma_rgpd {
	u8 gpd_flags;
	u8 non_used;
	__le16 data_allow_len;
	__le32 next_gpd_ptr;
	__le32 data_buff_bd_ptr;
	__le16 data_buff_len;
	u8 msb_byte;	/* [3:0]: data_ptr[35:32], [7:4]: next_gpd[35:32] */
	u8 non_used2;
} __packed;

struct lhif_header {
	__le16 pdcp_count;
	u8 flags;	/* [3:0]=flow, [6:4]=f, [7]=reserved */
	u8 meta;	/* [4:0]=netif, [7:5]=nw_type */
} __packed;

struct cldma_skb_ent {
	struct sk_buff *skb;
	dma_addr_t dma_addr;
	u32 dma_len;
};

struct mtk_ccci_cldma {
	struct mtk_ccci *md;
	struct device *dev;
	void __iomem *ao_base;
	void __iomem *pd_base;
	int irq;
	bool irq_enabled;
	bool started;
	bool txq_started;

	/* TX queue 0 descriptor ring */
	spinlock_t tx_lock;
	struct cldma_tgpd *tx_gpds;
	dma_addr_t tx_gpds_dma;
	struct cldma_skb_ent *tx_ents;
	u16 tx_head;	/* next GPD to populate */
	u16 tx_tail;	/* oldest GPD waiting completion */
	struct work_struct tx_reclaim_work;

	/* RX queue 0 descriptor ring */
	struct cldma_rgpd *rx_gpds;
	dma_addr_t rx_gpds_dma;
	struct cldma_skb_ent *rx_ents;
	u16 rx_idx;

	/* Shared NAPI instance & ccmni0..ccmni7 */
	struct net_device *napi_dev;
	struct napi_struct napi;
	struct net_device *netdevs[CLDMA_CCMNI_NUM];
};

struct mtk_cldma_ccmni_priv {
	struct mtk_ccci_cldma *cldma;
	u8 id;
};

static inline u32 cldma_ao_read(struct mtk_ccci_cldma *c, u32 reg)
{
	return readl(c->ao_base + reg);
}

static inline void cldma_ao_write(struct mtk_ccci_cldma *c, u32 reg, u32 val)
{
	writel(val, c->ao_base + reg);
}

static inline u32 cldma_pd_read(struct mtk_ccci_cldma *c, u32 reg)
{
	return readl(c->pd_base + reg);
}

static inline void cldma_pd_write(struct mtk_ccci_cldma *c, u32 reg, u32 val)
{
	writel(val, c->pd_base + reg);
}

/*
 * MT6771 AO MISC RX interrupt mask registers have RW quirk:
 * bits written to IMSR/IMCR must first be cleared in the paired register.
 */
static void cldma_write_ao_misc(struct mtk_ccci_cldma *c, u32 reg, u32 val)
{
	u32 paired = (reg == CLDMA_AP_L2RIMSR0) ? CLDMA_AP_L2RIMCR0 : CLDMA_AP_L2RIMSR0;
	u32 pv = cldma_ao_read(c, paired);

	cldma_ao_write(c, paired, pv & ~val);
	cldma_ao_write(c, reg, val);
}

/* MT6771 AP_L2RISAR0 places queue status bits at offsets 0, 8, 16, 24 */
static u32 cldma_reg_bit_gather(u32 reg_s)
{
	u32 reg_g = 0;
	u32 i = 0;

	while (reg_s && i < 4) {
		reg_g |= ((reg_s & 0x1U) << i);
		reg_s >>= 8;
		i++;
	}
	return reg_g;
}

static u32 cldma_reg_bit_scatter(u32 reg_g)
{
	u32 reg_s = 0;
	u32 i = 0;

	while (reg_g && i < 4) {
		reg_s |= ((reg_g & 0x1U) << (8 * i));
		reg_g >>= 1;
		i++;
	}
	return reg_s;
}

static void cldma_set_4msb(void __iomem *reg, int qno, dma_addr_t addr)
{
	u32 shift = qno * 4;
	u32 v = readl(reg);

	v &= ~(0xFU << shift);
	v |= (u32)((upper_32_bits(addr) & 0xFU) << shift);
	writel(v, reg);
}

static void cldma_set_start_addrs(struct mtk_ccci_cldma *c,
				  dma_addr_t tx_dma, dma_addr_t rx_dma)
{
	cldma_pd_write(c, CLDMA_AP_UL_START_ADDR_0, lower_32_bits(tx_dma));
	cldma_set_4msb(c->pd_base + CLDMA_AP_UL_START_ADDR_4MSB, 0, tx_dma);

	cldma_ao_write(c, CLDMA_AP_UL_START_ADDR_BK_0, lower_32_bits(tx_dma));
	cldma_set_4msb(c->ao_base + CLDMA_AP_UL_START_ADDR_BK_4MSB, 0, tx_dma);

	cldma_ao_write(c, CLDMA_AP_SO_START_ADDR_0, lower_32_bits(rx_dma));
	cldma_set_4msb(c->ao_base + CLDMA_AP_SO_START_ADDR_4MSB, 0, rx_dma);
}

static void cldma_gpd_set_addr_pair(u8 *msb_byte, __le32 *ptr_le,
				    dma_addr_t addr, bool is_next)
{
	u8 msb = *msb_byte;

	WRITE_ONCE(*ptr_le, cpu_to_le32(lower_32_bits(addr)));
	if (is_next) {
		msb = (msb & 0x0f) | (((upper_32_bits(addr) & 0x0f) << 4));
	} else {
		msb = (msb & 0xf0) | (upper_32_bits(addr) & 0x0f);
	}
	WRITE_ONCE(*msb_byte, msb);
}

static void cldma_mask_rx_irq(struct mtk_ccci_cldma *c)
{
	cldma_write_ao_misc(c, CLDMA_AP_L2RIMSR0,
			    CLDMA_RX_INT_DONE_Q0 | CLDMA_RX_INT_QE_Q0);
	cldma_ao_read(c, CLDMA_AP_L2RIMSR0);
}

static void cldma_unmask_rx_irq(struct mtk_ccci_cldma *c)
{
	cldma_write_ao_misc(c, CLDMA_AP_L2RIMCR0,
			    CLDMA_RX_INT_DONE_Q0 | CLDMA_RX_INT_QE_Q0);
	cldma_ao_read(c, CLDMA_AP_L2RIMCR0);
}

static void cldma_hw_reset(struct mtk_ccci_cldma *c)
{
	void __iomem *infra = c->md->infracfg_ao;
	u32 v;

	/* Pulse AO then PD CLDMA reset in INFRACFG_AO */
	v = readl(infra + INFRA_RST0_REG_AO);
	writel(v | CLDMA_AO_RST_MASK, infra + INFRA_RST0_REG_AO);
	udelay(10);
	v = readl(infra + INFRA_RST1_REG_AO);
	writel(v | CLDMA_AO_RST_MASK, infra + INFRA_RST1_REG_AO);

	v = readl(infra + INFRA_RST0_REG_PD);
	writel(v | CLDMA_PD_RST_MASK, infra + INFRA_RST0_REG_PD);
	udelay(10);
	v = readl(infra + INFRA_RST1_REG_PD);
	writel(v | CLDMA_PD_RST_MASK, infra + INFRA_RST1_REG_PD);

	/* Enable CLDMA IP busy wakeup signal */
	v = readl(infra + INFRA_CLDMA_CTRL_REG);
	writel(v | CLDMA_IP_BUSY_MASK, infra + INFRA_CLDMA_CTRL_REG);
}

static int cldma_alloc_rx_buf(struct mtk_ccci_cldma *c, u16 idx, gfp_t gfp)
{
	struct cldma_rgpd *rgpd = &c->rx_gpds[idx];
	struct cldma_skb_ent *ent = &c->rx_ents[idx];
	struct sk_buff *skb;
	dma_addr_t dma;

	/*
	 * Reserve 0 headroom extra so [4B lhif_header][IPv4/IPv6] aligns the
	 * IP header to a 4-byte boundary after skb_pull(4).
	 */
	skb = __netdev_alloc_skb(NULL, CLDMA_NET_RX_BUF, gfp);
	if (!skb)
		return -ENOMEM;

	dma = dma_map_single(c->dev, skb->data, CLDMA_NET_RX_BUF, DMA_FROM_DEVICE);
	if (dma_mapping_error(c->dev, dma)) {
		dev_kfree_skb_any(skb);
		return -ENOMEM;
	}

	ent->skb = skb;
	ent->dma_addr = dma;
	ent->dma_len = CLDMA_NET_RX_BUF;

	cldma_gpd_set_addr_pair(&rgpd->msb_byte, &rgpd->data_buff_bd_ptr, dma, false);
	WRITE_ONCE(rgpd->data_allow_len, cpu_to_le16(CLDMA_NET_RX_BUF));
	WRITE_ONCE(rgpd->data_buff_len, 0);
	dma_wmb();
	WRITE_ONCE(rgpd->gpd_flags, CLDMA_GPD_IOC | CLDMA_GPD_HWO);
	return 0;
}

static int cldma_init_rings(struct mtk_ccci_cldma *c)
{
	u16 i;
	int ret;

	memset(c->tx_gpds, 0, CLDMA_TXQ_LEN * sizeof(*c->tx_gpds));
	for (i = 0; i < CLDMA_TXQ_LEN; i++) {
		dma_addr_t next_dma = c->tx_gpds_dma +
			(((i + 1) & (CLDMA_TXQ_LEN - 1)) * sizeof(*c->tx_gpds));

		c->tx_gpds[i].gpd_flags = CLDMA_GPD_IOC;
		cldma_gpd_set_addr_pair(&c->tx_gpds[i].msb_byte,
					&c->tx_gpds[i].next_gpd_ptr,
					next_dma, true);
	}
	c->tx_head = 0;
	c->tx_tail = 0;

	memset(c->rx_gpds, 0, CLDMA_RXQ_LEN * sizeof(*c->rx_gpds));
	for (i = 0; i < CLDMA_RXQ_LEN; i++) {
		dma_addr_t next_dma = c->rx_gpds_dma +
			(((i + 1) & (CLDMA_RXQ_LEN - 1)) * sizeof(*c->rx_gpds));

		cldma_gpd_set_addr_pair(&c->rx_gpds[i].msb_byte,
					&c->rx_gpds[i].next_gpd_ptr,
					next_dma, true);
		ret = cldma_alloc_rx_buf(c, i, GFP_KERNEL);
		if (ret)
			return ret;
	}
	c->rx_idx = 0;
	return 0;
}

static void cldma_free_ring_skbs(struct mtk_ccci_cldma *c)
{
	unsigned long flags;
	u16 i;

	spin_lock_irqsave(&c->tx_lock, flags);
	for (i = 0; i < CLDMA_TXQ_LEN; i++) {
		if (c->tx_ents[i].skb) {
			dma_unmap_single(c->dev, c->tx_ents[i].dma_addr,
					 c->tx_ents[i].dma_len, DMA_TO_DEVICE);
			dev_kfree_skb_any(c->tx_ents[i].skb);
			c->tx_ents[i].skb = NULL;
			c->tx_ents[i].dma_addr = 0;
			c->tx_ents[i].dma_len = 0;
		}
		WRITE_ONCE(c->tx_gpds[i].gpd_flags, CLDMA_GPD_IOC);
	}
	c->tx_head = 0;
	c->tx_tail = 0;
	spin_unlock_irqrestore(&c->tx_lock, flags);

	for (i = 0; i < CLDMA_RXQ_LEN; i++) {
		if (c->rx_ents[i].skb) {
			dma_unmap_single(c->dev, c->rx_ents[i].dma_addr,
					 c->rx_ents[i].dma_len, DMA_FROM_DEVICE);
			dev_kfree_skb_any(c->rx_ents[i].skb);
			c->rx_ents[i].skb = NULL;
			c->rx_ents[i].dma_addr = 0;
			c->rx_ents[i].dma_len = 0;
		}
		WRITE_ONCE(c->rx_gpds[i].gpd_flags, 0);
	}
	c->rx_idx = 0;
}

static void cldma_tx_reclaim_locked(struct mtk_ccci_cldma *c)
{
	while (c->tx_tail != c->tx_head) {
		u16 idx = c->tx_tail & (CLDMA_TXQ_LEN - 1);
		struct cldma_tgpd *tgpd = &c->tx_gpds[idx];
		struct cldma_skb_ent *ent = &c->tx_ents[idx];

		if (READ_ONCE(tgpd->gpd_flags) & CLDMA_GPD_HWO)
			break;

		dma_rmb();
		if (ent->skb) {
			dma_unmap_single(c->dev, ent->dma_addr, ent->dma_len,
					 DMA_TO_DEVICE);
			dev_consume_skb_any(ent->skb);
			ent->skb = NULL;
			ent->dma_addr = 0;
			ent->dma_len = 0;
		}
		c->tx_tail++;
	}
}

static void cldma_tx_reclaim_work_fn(struct work_struct *work)
{
	struct mtk_ccci_cldma *c =
		container_of(work, struct mtk_ccci_cldma, tx_reclaim_work);
	unsigned long flags;

	spin_lock_irqsave(&c->tx_lock, flags);
	if (c->started) {
		cldma_tx_reclaim_locked(c);
		if (c->tx_tail != c->tx_head &&
		    !(cldma_pd_read(c, CLDMA_AP_UL_STATUS) & CLDMA_Q0_BIT)) {
			cldma_pd_write(c, CLDMA_AP_UL_RESUME_CMD, CLDMA_Q0_BIT);
			cldma_pd_read(c, CLDMA_AP_UL_RESUME_CMD);
		}
		cldma_pd_write(c, CLDMA_AP_L2TIMCR0,
			       CLDMA_TX_INT_DONE_Q0 | CLDMA_TX_INT_QE_Q0);
	}
	spin_unlock_irqrestore(&c->tx_lock, flags);
}

static void cldma_deliver_rx_skb(struct mtk_ccci_cldma *c, struct sk_buff *skb)
{
	struct lhif_header lhif;
	struct net_device *ndev;
	u8 netif_id;

	if (skb->len < sizeof(lhif)) {
		dev_kfree_skb_any(skb);
		return;
	}

	memcpy(&lhif, skb->data, sizeof(lhif));
	skb_pull(skb, sizeof(lhif));
	netif_id = lhif.meta & 0x1f;

	if (netif_id >= CLDMA_CCMNI_NUM || skb->len < 1) {
		dev_kfree_skb_any(skb);
		return;
	}

	ndev = c->netdevs[netif_id];
	if (!ndev || !(ndev->flags & IFF_UP)) {
		dev_kfree_skb_any(skb);
		return;
	}

	switch (skb->data[0] & 0xf0) {
	case 0x40:
		skb->protocol = htons(ETH_P_IP);
		break;
	case 0x60:
		skb->protocol = htons(ETH_P_IPV6);
		break;
	default:
		ndev->stats.rx_dropped++;
		dev_kfree_skb_any(skb);
		return;
	}

	skb->dev = ndev;
	skb_reset_mac_header(skb);
	skb_reset_network_header(skb);
	skb->ip_summed = CHECKSUM_NONE;

	ndev->stats.rx_packets++;
	ndev->stats.rx_bytes += skb->len;
	napi_gro_receive(&c->napi, skb);
}

static int mtk_ccci_cldma_napi_poll(struct napi_struct *napi, int budget)
{
	struct mtk_ccci_cldma *c = container_of(napi, struct mtk_ccci_cldma, napi);
	int work_done = 0;
	bool refilled = false;

	if (!c->started) {
		napi_complete(napi);
		return 0;
	}

	while (work_done < budget) {
		u16 idx = c->rx_idx;
		struct cldma_rgpd *rgpd = &c->rx_gpds[idx];
		struct cldma_skb_ent *ent = &c->rx_ents[idx];
		struct sk_buff *rx_skb;
		u16 rx_len;

		if (READ_ONCE(rgpd->gpd_flags) & CLDMA_GPD_HWO)
			break;
		if (!ent->skb)
			break;

		dma_rmb();
		rx_len = le16_to_cpu(READ_ONCE(rgpd->data_buff_len));
		rx_skb = ent->skb;

		dma_unmap_single(c->dev, ent->dma_addr, ent->dma_len,
				 DMA_FROM_DEVICE);
		ent->skb = NULL;
		ent->dma_addr = 0;
		ent->dma_len = 0;

		if (cldma_alloc_rx_buf(c, idx, GFP_ATOMIC) == 0) {
			refilled = true;
		} else {
			/* Re-arm original buffer on OOM so the ring stays intact */
			dma_addr_t dma = dma_map_single(c->dev, rx_skb->data,
							CLDMA_NET_RX_BUF,
							DMA_FROM_DEVICE);
			if (!dma_mapping_error(c->dev, dma)) {
				ent->skb = rx_skb;
				ent->dma_addr = dma;
				ent->dma_len = CLDMA_NET_RX_BUF;
				cldma_gpd_set_addr_pair(&rgpd->msb_byte,
							&rgpd->data_buff_bd_ptr,
							dma, false);
				WRITE_ONCE(rgpd->data_buff_len, 0);
				dma_wmb();
				WRITE_ONCE(rgpd->gpd_flags,
					   CLDMA_GPD_IOC | CLDMA_GPD_HWO);
			} else {
				dev_kfree_skb_any(rx_skb);
			}
			break;
		}

		c->rx_idx = (idx + 1) & (CLDMA_RXQ_LEN - 1);

		if (rx_len > CLDMA_NET_RX_BUF) {
			dev_kfree_skb_any(rx_skb);
		} else {
			skb_put(rx_skb, rx_len);
			cldma_deliver_rx_skb(c, rx_skb);
		}
		work_done++;
	}

	if (refilled && !(cldma_ao_read(c, CLDMA_AP_SO_STATUS) & CLDMA_Q0_BIT)) {
		cldma_pd_write(c, CLDMA_AP_SO_RESUME_CMD, CLDMA_Q0_BIT);
		cldma_pd_read(c, CLDMA_AP_SO_RESUME_CMD);
	}

	if (work_done < budget) {
		struct cldma_rgpd *next = &c->rx_gpds[c->rx_idx];

		if (!(READ_ONCE(next->gpd_flags) & CLDMA_GPD_HWO) &&
		    c->rx_ents[c->rx_idx].skb)
			return budget;

		if (napi_complete_done(napi, work_done)) {
			cldma_unmask_rx_irq(c);
			if (!(READ_ONCE(next->gpd_flags) & CLDMA_GPD_HWO) &&
			    c->rx_ents[c->rx_idx].skb) {
				cldma_mask_rx_irq(c);
				napi_schedule(napi);
			}
		}
	}

	return work_done;
}

static irqreturn_t mtk_ccci_cldma_isr(int irq, void *data)
{
	struct mtk_ccci_cldma *c = data;
	u32 l2_tx, l2_tx_msk, l2_rx_raw, l2_rx, l2_rx_msk;
	u32 ip_busy;

	l2_tx = cldma_pd_read(c, CLDMA_AP_L2TISAR0);
	l2_tx_msk = cldma_pd_read(c, CLDMA_AP_L2TIMR0);
	l2_tx &= ~l2_tx_msk;

	l2_rx_raw = cldma_pd_read(c, CLDMA_AP_L2RISAR0);
	l2_rx_msk = cldma_ao_read(c, CLDMA_AP_L2RIMR0);
	l2_rx = cldma_reg_bit_gather(l2_rx_raw) & ~l2_rx_msk;

	ip_busy = cldma_pd_read(c, CLDMA_AP_CLDMA_IP_BUSY);
	if (ip_busy)
		cldma_pd_write(c, CLDMA_AP_CLDMA_IP_BUSY, ip_busy);

	if (l2_tx & (BIT(8) | BIT(9) | BIT(10) | BIT(11))) {
		dev_err_ratelimited(c->dev,
				    "CLDMA TX err L2=0x%x L3=(0x%x/0x%x) UL_ERR=0x%x\n",
				    l2_tx,
				    cldma_pd_read(c, CLDMA_AP_L3TISAR0),
				    cldma_pd_read(c, CLDMA_AP_L3TISAR1),
				    cldma_pd_read(c, CLDMA_AP_UL_ERROR));
	}

	if (l2_rx & (BIT(2) | BIT(3))) {
		dev_err_ratelimited(c->dev,
				    "CLDMA RX err L2=0x%x L3=(0x%x/0x%x) SO_ERR=0x%x\n",
				    l2_rx,
				    cldma_pd_read(c, CLDMA_AP_L3RISAR0),
				    cldma_pd_read(c, CLDMA_AP_L3RISAR1),
				    cldma_pd_read(c, CLDMA_AP_SO_ERROR));
	}

	if (l2_tx) {
		cldma_pd_write(c, CLDMA_AP_L2TISAR0, l2_tx);
		if (l2_tx & (CLDMA_TX_INT_DONE_Q0 | CLDMA_TX_INT_QE_Q0)) {
			cldma_pd_write(c, CLDMA_AP_L2TIMSR0,
				       CLDMA_TX_INT_DONE_Q0 | CLDMA_TX_INT_QE_Q0);
			queue_work(c->md->wq, &c->tx_reclaim_work);
		}
	}

	if (l2_rx) {
		cldma_pd_write(c, CLDMA_AP_L2RISAR0,
			       cldma_reg_bit_scatter(l2_rx));
		if (l2_rx & (CLDMA_RX_INT_DONE_Q0 | CLDMA_RX_INT_QE_Q0)) {
			cldma_mask_rx_irq(c);
			napi_schedule(&c->napi);
		}
	}

	return IRQ_HANDLED;
}

static netdev_tx_t mtk_cldma_ccmni_xmit(struct sk_buff *skb,
					struct net_device *ndev)
{
	struct mtk_cldma_ccmni_priv *priv = netdev_priv(ndev);
	struct mtk_ccci_cldma *c = priv->cldma;
	struct cldma_tgpd *tgpd;
	struct cldma_skb_ent *ent;
	unsigned long flags;
	dma_addr_t dma;
	u16 used, idx;
	u32 len;

	if (!c->started || c->md->state != MD_STATE_READY || skb->len < 1)
		goto drop;

	if (skb_linearize(skb))
		goto drop;

	len = skb->len;
	dma = dma_map_single(c->dev, skb->data, len, DMA_TO_DEVICE);
	if (dma_mapping_error(c->dev, dma))
		goto drop;

	spin_lock_irqsave(&c->tx_lock, flags);
	if (!c->started) {
		spin_unlock_irqrestore(&c->tx_lock, flags);
		dma_unmap_single(c->dev, dma, len, DMA_TO_DEVICE);
		goto drop;
	}

	used = (u16)(c->tx_head - c->tx_tail);
	if (used >= CLDMA_TXQ_LEN - 1) {
		cldma_tx_reclaim_locked(c);
		used = (u16)(c->tx_head - c->tx_tail);
		if (used >= CLDMA_TXQ_LEN - 1) {
			spin_unlock_irqrestore(&c->tx_lock, flags);
			dma_unmap_single(c->dev, dma, len, DMA_TO_DEVICE);
			goto drop;
		}
	}

	idx = c->tx_head & (CLDMA_TXQ_LEN - 1);
	tgpd = &c->tx_gpds[idx];
	ent = &c->tx_ents[idx];

	ent->skb = skb;
	ent->dma_addr = dma;
	ent->dma_len = len;

	cldma_gpd_set_addr_pair(&tgpd->msb_byte, &tgpd->data_buff_bd_ptr, dma, false);
	WRITE_ONCE(tgpd->data_buff_len, cpu_to_le16(len));
	WRITE_ONCE(tgpd->netif, priv->id & 0x1f);
	WRITE_ONCE(tgpd->psn, 0);
	WRITE_ONCE(tgpd->non_used, 1);
	dma_wmb();
	WRITE_ONCE(tgpd->gpd_flags, CLDMA_GPD_IOC | CLDMA_GPD_HWO);
	c->tx_head++;

	if (!c->txq_started) {
		cldma_pd_write(c, CLDMA_AP_UL_START_CMD, CLDMA_Q0_BIT);
		cldma_pd_read(c, CLDMA_AP_UL_START_CMD);
		c->txq_started = true;
	} else if (!(cldma_pd_read(c, CLDMA_AP_UL_STATUS) & CLDMA_Q0_BIT)) {
		cldma_pd_write(c, CLDMA_AP_UL_RESUME_CMD, CLDMA_Q0_BIT);
		cldma_pd_read(c, CLDMA_AP_UL_RESUME_CMD);
	}

	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += len;
	spin_unlock_irqrestore(&c->tx_lock, flags);
	return NETDEV_TX_OK;

drop:
	ndev->stats.tx_dropped++;
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

static int mtk_cldma_ccmni_open(struct net_device *ndev)
{
	netif_start_queue(ndev);
	return 0;
}

static int mtk_cldma_ccmni_stop(struct net_device *ndev)
{
	netif_stop_queue(ndev);
	return 0;
}

static const struct net_device_ops mtk_cldma_ccmni_ops = {
	.ndo_open	= mtk_cldma_ccmni_open,
	.ndo_stop	= mtk_cldma_ccmni_stop,
	.ndo_start_xmit	= mtk_cldma_ccmni_xmit,
};

static void mtk_cldma_ccmni_setup(struct net_device *ndev)
{
	ndev->netdev_ops = &mtk_cldma_ccmni_ops;
	ndev->type = ARPHRD_NONE;
	ndev->flags = IFF_POINTOPOINT | IFF_NOARP;
	ndev->mtu = 1500;
	ndev->min_mtu = 68;
	ndev->max_mtu = 3500;
	ndev->tx_queue_len = 1000;
	ndev->hard_header_len = 0;
	ndev->addr_len = 0;
}

int mtk_ccci_cldma_start(struct mtk_ccci *md)
{
	struct mtk_ccci_cldma *c = md->cldma;
	int i, ret;
	u32 v;

	if (!c || c->started)
		return 0;

	cldma_hw_reset(c);

	ret = cldma_init_rings(c);
	if (ret) {
		cldma_free_ring_skbs(c);
		return ret;
	}

	/* Configure MT6771 (MD6293) CLDMA MTU and enable AP OUT DMA */
	cldma_ao_write(c, CLDMA_AP_DL_MTU_SIZE, CLDMA_NET_RX_BUF);
	v = cldma_ao_read(c, CLDMA_AP_SO_CFG);
	cldma_ao_write(c, CLDMA_AP_SO_CFG, v | BIT(0));

	cldma_set_start_addrs(c, c->tx_gpds_dma, c->rx_gpds_dma);
	wmb();

	/* Clear any stale pending interrupts */
	cldma_pd_write(c, CLDMA_AP_L2TISAR0, 0xffffffff);
	cldma_pd_write(c, CLDMA_AP_L2RISAR0, 0xffffffff);
	cldma_pd_write(c, CLDMA_AP_L3TISAR0, 0xffffffff);
	cldma_pd_write(c, CLDMA_AP_L3TISAR1, 0xffffffff);
	cldma_pd_write(c, CLDMA_AP_L3RISAR0, 0xffffffff);
	cldma_pd_write(c, CLDMA_AP_L3RISAR1, 0xffffffff);

	c->txq_started = false;
	c->started = true;

	napi_enable(&c->napi);
	if (!c->irq_enabled) {
		enable_irq(c->irq);
		c->irq_enabled = true;
	}

	/* Start RX queue 0 */
	cldma_pd_write(c, CLDMA_AP_SO_START_CMD, CLDMA_Q0_BIT);
	cldma_pd_read(c, CLDMA_AP_SO_START_CMD);

	/* Enable L2 TX/RX Q0 interrupts and L3 error interrupts */
	cldma_pd_write(c, CLDMA_AP_L2TIMCR0, CLDMA_TX_Q0_INT_MASK);
	cldma_write_ao_misc(c, CLDMA_AP_L2RIMCR0, CLDMA_RX_Q0_INT_MASK);
	cldma_pd_write(c, CLDMA_AP_L3TIMCR0, 0xffffffff);
	cldma_pd_write(c, CLDMA_AP_L3TIMCR1, 0xffffffff);
	cldma_pd_write(c, CLDMA_AP_L3RIMCR0, 0xffffffff);
	cldma_pd_write(c, CLDMA_AP_L3RIMCR1, 0xffffffff);

	for (i = 0; i < CLDMA_CCMNI_NUM; i++) {
		if (c->netdevs[i])
			netif_carrier_on(c->netdevs[i]);
	}

	dev_info(c->dev,
		 "CLDMA started (TXQ0=%u RXQ0=%u SO_CFG=0x%08x SO_STA=0x%08x)\n",
		 CLDMA_TXQ_LEN, CLDMA_RXQ_LEN,
		 cldma_ao_read(c, CLDMA_AP_SO_CFG),
		 cldma_ao_read(c, CLDMA_AP_SO_STATUS));
	return 0;
}

void mtk_ccci_cldma_stop(struct mtk_ccci *md)
{
	struct mtk_ccci_cldma *c = md->cldma;
	u32 v;
	int i;

	if (!c || !c->started)
		return;

	c->started = false;

	for (i = 0; i < CLDMA_CCMNI_NUM; i++) {
		if (c->netdevs[i])
			netif_carrier_off(c->netdevs[i]);
	}

	/* Mask L2/L3 interrupts and stop DMA queues */
	cldma_pd_write(c, CLDMA_AP_L2TIMSR0, 0xffffffff);
	cldma_write_ao_misc(c, CLDMA_AP_L2RIMSR0, 0xffffffff);
	cldma_pd_write(c, CLDMA_AP_L3TIMSR0, 0xffffffff);
	cldma_pd_write(c, CLDMA_AP_L3TIMSR1, 0xffffffff);
	cldma_pd_write(c, CLDMA_AP_L3RIMSR0, 0xffffffff);
	cldma_pd_write(c, CLDMA_AP_L3RIMSR1, 0xffffffff);

	cldma_pd_write(c, CLDMA_AP_UL_STOP_CMD, CLDMA_Q0_BIT);
	cldma_pd_read(c, CLDMA_AP_UL_STOP_CMD);
	cldma_pd_write(c, CLDMA_AP_SO_STOP_CMD, CLDMA_Q0_BIT);
	cldma_pd_read(c, CLDMA_AP_SO_STOP_CMD);
	readl_poll_timeout_atomic(c->pd_base + CLDMA_AP_CLDMA_IP_BUSY, v,
				  v == 0, 10, 5000);

	if (c->irq_enabled) {
		disable_irq(c->irq);
		c->irq_enabled = false;
	}

	cancel_work_sync(&c->tx_reclaim_work);
	napi_disable(&c->napi);
	cldma_free_ring_skbs(c);
	cldma_hw_reset(c);

	dev_info(c->dev, "CLDMA stopped\n");
}

void mtk_ccci_cldma_dump_regs(struct mtk_ccci *md)
{
	struct mtk_ccci_cldma *c = md->cldma;

	if (!c)
		return;

	dev_info(c->dev,
		 "CLDMA: UL_STA=0x%x SO_STA=0x%x SO_CFG=0x%x L2TISAR=0x%x L2RISAR=0x%x BUSY=0x%x\n",
		 cldma_pd_read(c, CLDMA_AP_UL_STATUS),
		 cldma_ao_read(c, CLDMA_AP_SO_STATUS),
		 cldma_ao_read(c, CLDMA_AP_SO_CFG),
		 cldma_pd_read(c, CLDMA_AP_L2TISAR0),
		 cldma_pd_read(c, CLDMA_AP_L2RISAR0),
		 cldma_pd_read(c, CLDMA_AP_CLDMA_IP_BUSY));
}

int mtk_ccci_cldma_init(struct mtk_ccci *md)
{
	struct device *dev = md->dev;
	struct mtk_ccci_cldma *c;
	int i, ret;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;

	c->md = md;
	c->dev = dev;
	c->irq = md->cldma_irq;
	spin_lock_init(&c->tx_lock);
	INIT_WORK(&c->tx_reclaim_work, cldma_tx_reclaim_work_fn);

	c->ao_base = devm_platform_ioremap_resource_byname(to_platform_device(dev), "cldma_ap_ao");
	if (IS_ERR(c->ao_base))
		return PTR_ERR(c->ao_base);
	c->pd_base = devm_platform_ioremap_resource_byname(to_platform_device(dev), "cldma_ap_pd");
	if (IS_ERR(c->pd_base))
		return PTR_ERR(c->pd_base);

	c->tx_gpds = dmam_alloc_coherent(dev,
					 CLDMA_TXQ_LEN * sizeof(*c->tx_gpds),
					 &c->tx_gpds_dma, GFP_KERNEL);
	c->rx_gpds = dmam_alloc_coherent(dev,
					 CLDMA_RXQ_LEN * sizeof(*c->rx_gpds),
					 &c->rx_gpds_dma, GFP_KERNEL);
	c->tx_ents = devm_kcalloc(dev, CLDMA_TXQ_LEN, sizeof(*c->tx_ents),
				  GFP_KERNEL);
	c->rx_ents = devm_kcalloc(dev, CLDMA_RXQ_LEN, sizeof(*c->rx_ents),
				  GFP_KERNEL);
	if (!c->tx_gpds || !c->rx_gpds || !c->tx_ents || !c->rx_ents)
		return -ENOMEM;

	if (upper_32_bits(c->tx_gpds_dma) > 0xf ||
	    upper_32_bits(c->rx_gpds_dma) > 0xf) {
		dev_err(dev, "CLDMA GPD DMA exceeds 36-bit range: tx=%pad rx=%pad\n",
			&c->tx_gpds_dma, &c->rx_gpds_dma);
		return -EINVAL;
	}

	c->napi_dev = alloc_netdev_dummy(0);
	if (!c->napi_dev)
		return -ENOMEM;
	netif_napi_add_weight(c->napi_dev, &c->napi, mtk_ccci_cldma_napi_poll, 64);

	irq_set_status_flags(c->irq, IRQ_NOAUTOEN);
	ret = devm_request_irq(dev, c->irq, mtk_ccci_cldma_isr,
			       0, "mtk-ccci-cldma", c);
	if (ret) {
		dev_err(dev, "failed to request CLDMA IRQ %d: %d\n", c->irq, ret);
		goto err_napi;
	}

	for (i = 0; i < CLDMA_CCMNI_NUM; i++) {
		struct net_device *ndev;
		struct mtk_cldma_ccmni_priv *priv;
		char name[IFNAMSIZ];

		snprintf(name, sizeof(name), "ccmni%d", i);
		ndev = alloc_netdev(sizeof(*priv), name, NET_NAME_ENUM,
				    mtk_cldma_ccmni_setup);
		if (!ndev) {
			ret = -ENOMEM;
			goto err_netdevs;
		}
		SET_NETDEV_DEV(ndev, dev);
		priv = netdev_priv(ndev);
		priv->cldma = c;
		priv->id = i;
		netif_carrier_off(ndev);

		ret = register_netdev(ndev);
		if (ret) {
			free_netdev(ndev);
			goto err_netdevs;
		}
		c->netdevs[i] = ndev;
	}

	md->cldma = c;
	return 0;

err_netdevs:
	while (--i >= 0) {
		if (c->netdevs[i]) {
			unregister_netdev(c->netdevs[i]);
			free_netdev(c->netdevs[i]);
		}
	}
err_napi:
	netif_napi_del(&c->napi);
	free_netdev(c->napi_dev);
	return ret;
}

void mtk_ccci_cldma_fini(struct mtk_ccci *md)
{
	struct mtk_ccci_cldma *c = md->cldma;
	int i;

	if (!c)
		return;

	mtk_ccci_cldma_stop(md);
	for (i = 0; i < CLDMA_CCMNI_NUM; i++) {
		if (c->netdevs[i]) {
			unregister_netdev(c->netdevs[i]);
			free_netdev(c->netdevs[i]);
			c->netdevs[i] = NULL;
		}
	}
	netif_napi_del(&c->napi);
	free_netdev(c->napi_dev);
	md->cldma = NULL;
}
