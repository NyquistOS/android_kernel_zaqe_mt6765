/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MT6765 video decoder: register-level helpers shared by the codec backends.
 *
 * MT6765 has no video co-processor; the CPU programs the decoder core
 * (VLD, VLD_TOP, MC, AVC_VLD, AVC_MV, PP, MISC) directly.
 */

#ifndef _VDEC_MT6765_HW_H_
#define _VDEC_MT6765_HW_H_

#include <linux/bits.h>
#include <linux/io.h>
#include <linux/types.h>

struct mtk_vcodec_dec_ctx;
struct regmap;

/* VCODECSYS (GCON) */
#define MT6765_GCON_CG_STA		0x00
#define MT6765_GCON_CG_VDEC		BIT(12)
#define MT6765_GCON_DEC_EN		0x10
#define MT6765_GCON_CODEC_SEL		0x20
#define MT6765_CODEC_SEL_VDEC		2

/* VLD (common bitstream engine) */
#define VLD_PROC			0x8c
#define VLD_PROC_FETCH_START		BIT(20)
#define VLD_PROC_SHIFTER_INIT		BIT(23)
#define VLD_RPTR			0xb0
#define VLD_RING_START			0xb4
#define VLD_RING_END			0xb8
#define VLD_CTRL_C0			0xc0
#define VLD_CTRL_CC			0xcc
#define VLD_FETCH_STATUS		0xe8
#define VLD_FETCH_DONE			BIT(0)
#define VLD_FIFO_CTRL			0xec
#define VLD_FIFO_CTRL_BIT28		BIT(28)
#define VLD_BUSY			0xf4
#define VLD_BUSY_ACTIVE			BIT(15)
#define VLD_BUSY_IDLE			BIT(0)
#define VLD_DRAM_PTR			0xfc
#define VLD_SRST			0x108
#define VLD_WPTR			0x110
#define VLD_SCL_ADDR			0x260
#define VLD_SCL_DATA			0x264

/* VLD_TOP */
#define VLDTOP_BS_WORKBUF		0x28
#define VLDTOP_ERR_MASK0		0x50
#define VLDTOP_CTRL54			0x54
#define VLDTOP_ERR_MASK1		0x58
#define VLDTOP_PIC_MB_SIZE		0x68
#define VLDTOP_PIC_TOTAL_MBS		0x6c
#define VLDTOP_PIC_PIX_SIZE		0x70
#define VLDTOP_CTRL9C			0x9c
#define VLDTOP_BIT_DEPTH		0x100

/* MC */
#define MC_CTRL24			0x24
#define MC_MB_X				0x28
#define MC_MB_Y				0x2c
#define MC_CTRL90			0x90
#define MC_PIC_W			0x208
#define MC_PIC_H			0x20c
#define MC_OUT_EN			0x220
#define MC_OUT_Y			0x224
#define MC_OUT_C			0x228
#define MC_OUT_PITCH_MB			0x22c
#define MC_CTRL238			0x238
#define MC_CTRL250			0x250
#define MC_OUT_MB_W_M1			0x260
#define MC_OUT_MB_H_M1			0x264
#define MC_P_LIST_Y(i)			(0x3dc + 4 * (i))
#define MC_B0_LIST_Y(i)			(0x45c + 4 * (i))
#define MC_B1_LIST_Y(i)			(0x4dc + 4 * (i))
#define MC_CHROMA_OFFSET		0x55c
#define MC_CUR_Y			0x560
#define MC_P_BOTTOM_MASK		0x564
#define MC_B0_BOTTOM_MASK		0x568
#define MC_B1_BOTTOM_MASK		0x56c
#define MC_CTRL5E4			0x5e4
#define MC_CTRL768			0x768
#define MC_OUT_END			0x850
#define MC_OUT_START			0x854
#define MC_OUT_GUARD_EN			0x858
#define MC_CTRL920			0x920
#define MC_PITCH_MB2			0x980
#define MC_ROWBUF_A			0xa20
#define MC_ROWBUF_B			0xa24

/* AVC_VLD */
#define AVLD_BS_PEEK			0x000
#define AVLD_BS_SHIFT(n)		(4 * (n))
#define AVLD_CTRL			0x84
#define AVLD_CTRL_DEFAULT		0xae00e007
#define AVLD_SPS			0x88
#define AVLD_FIRST_MB			0x8c
#define AVLD_PPS			0x90
#define AVLD_PPS2			0x94
#define AVLD_SHDR1			0x98
#define AVLD_SHDR2			0x9c
#define AVLD_MAX_FRAME_NUM		0xa0
#define AVLD_CURR_PIC_NUM		0xa4
#define AVLD_P_PICNUM(i)		(0xa8 + 4 * (i))
#define AVLD_B0_PICNUM(i)		(0x128 + 4 * (i))
#define AVLD_B1_PICNUM(i)		(0x1a8 + 4 * (i))
#define AVLD_PICNUM_LONG_TERM		BIT(19)
#define AVLD_INIT_P_LIST		0x228
#define AVLD_REORDER			0x22c
#define AVLD_PRED_WEIGHT		0x230
#define AVLD_CABAC_INIT			0x234
#define AVLD_DEC_START			0x238
#define AVLD_UE				0x23c
#define AVLD_SE				0x240
#define AVLD_STATUS25C			0x25c
#define AVLD_STATUS25C_CABAC_BUSY	BIT(25)
#define AVLD_ERR_MASK2			0x26c
#define AVLD_PIC_DONE			0x278
#define AVLD_PIC_DONE_BIT		BIT(31)
#define AVLD_ERR_MASK			0x280
#define AVLD_ERR_STATUS			0x284
#define AVLD_SHIFTER_HOLD		0x28c
#define AVLD_MODE2C8			0x2c8
#define AVLD_CTRL2D0			0x2d0
#define AVLD_CTRL2D4			0x2d4
#define AVLD_ERR_MB			0x2e4

/* AVC_MV */
#define AMV_P_POC(i)			(4 * (i))
#define AMV_B0_POC(i)			(0x80 + 4 * (i))
#define AMV_B1_POC(i)			(0x100 + 4 * (i))
#define AMV_COL_MV(i)			(0x180 + 4 * (i))
#define AMV_CUR_POC			0x200
#define AMV_CUR_TOP_POC			0x204
#define AMV_CUR_BOT_POC			0x208
#define AMV_CUR_MV			0x20c
#define AMV_CTRL220			0x220
#define AMV_CTRL220_DIRECT_8X8		BIT(5)

#define AMV_POC_MASK			GENMASK(17, 0)
#define AMV_POC_LONG_TERM		BIT(20)
#define AMV_POC_TOP_FIRST		BIT(21)
#define AMV_POC_BOTTOM			BIT(22)
#define AMV_POC_SLOT_SHIFT		23

/* PP */
#define PP_CTRL3C			0x3c

/* MISC */
#define MISC_CTRL00			0x00
#define MISC_CTRL04			0x04
#define MISC_CRC(i)			(0x0c + 4 * (i))
#define MISC_CTRL28			0x28
#define MISC_PP_GUARD_START		0x3c
#define MISC_PP_GUARD_END		0x40
#define MISC_MV_GUARD_START		0x54
#define MISC_MV_GUARD_END		0x58
#define MISC_GUARD_STATUS		0x6c
#define MISC_SYS_SEL			0x84
#define MISC_IRQ_CFG			0xa4
#define MISC_SPEC_CON			0xc8
#define MISC_FUNC_CON			0xcc
#define MISC_DCM_CON			0xec
#define MISC_CTRLF0			0xf0
#define MISC_SRST			0xf4
#define MISC_BREAK			0x100
#define MISC_BREAK_STATUS		0x104
#define MISC_CTRL160			0x160
#define MISC_CTRL178			0x178

/* Working buffer sizes used by the decoder core */
#define MT6765_VDEC_ROWBUF_A_SZ		0xf000
#define MT6765_VDEC_ROWBUF_B_SZ		0x1e000
#define MT6765_VDEC_VLD_WORKBUF_SZ	0x8000
#define MT6765_VDEC_MV_PER_MB		64

/* Bytes the driver needs after the bitstream (terminating AUD + slack). */
#define MT6765_VDEC_BS_PADDING		0x200

struct mt6765_vdec_hw {
	void __iomem *misc;
	void __iomem *vld;
	void __iomem *top;
	void __iomem *mc;
	void __iomem *avld;
	void __iomem *amv;
	void __iomem *pp;
	void __iomem *hevc;	/* HEVC_VLD; NULL if the devicetree omits it */
	struct regmap *sys;
	struct device *dev;
};

static inline void mt6765_setbits(void __iomem *reg, u32 bits)
{
	writel(readl(reg) | bits, reg);
}

static inline void mt6765_clrbits(void __iomem *reg, u32 bits)
{
	writel(readl(reg) & ~bits, reg);
}

void mt6765_vdec_hw_get(struct mt6765_vdec_hw *hw, struct mtk_vcodec_dec_ctx *ctx);
int mt6765_vdec_select(struct mt6765_vdec_hw *hw);
int mt6765_vdec_reset(struct mt6765_vdec_hw *hw);
int mt6765_vdec_vld_init(struct mt6765_vdec_hw *hw, dma_addr_t bs, size_t len,
			 size_t offset, dma_addr_t workbuf);

/* HW barrel shifter: the hardware removes emulation prevention bytes. */
u32 mt6765_vdec_bits(struct mt6765_vdec_hw *hw, unsigned int n);
u32 mt6765_vdec_ue(struct mt6765_vdec_hw *hw);
s32 mt6765_vdec_se(struct mt6765_vdec_hw *hw);
void mt6765_vdec_skip(struct mt6765_vdec_hw *hw, unsigned int n);

void mt6765_vdec_write_scaling_list(struct mt6765_vdec_hw *hw, unsigned int idx,
				    const u8 *coeffs);
int mt6765_vdec_poll_set(struct mt6765_vdec_hw *hw, void __iomem *reg);
void mt6765_vdec_break(struct mt6765_vdec_hw *hw);

#endif /* _VDEC_MT6765_HW_H_ */
