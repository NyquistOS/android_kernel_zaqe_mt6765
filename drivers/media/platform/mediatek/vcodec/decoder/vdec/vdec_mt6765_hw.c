// SPDX-License-Identifier: GPL-2.0
/*
 * MT6765 video decoder: register-level helpers shared by the codec backends.
 *
 * The sequences below were derived by observing how the decoder core is
 * driven on MT6765 devices; see device/zaqe/p30/docs/vdec-mt6765.md in the
 * NyquistOS tree for the derivation and the confidence of each step.
 */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/regmap.h>

#include <asm/unaligned.h>

#include "../mtk_vcodec_dec_drv.h"
#include "vdec_mt6765_hw.h"

void mt6765_vdec_hw_get(struct mt6765_vdec_hw *hw, struct mtk_vcodec_dec_ctx *ctx)
{
	struct mtk_vcodec_dec_dev *dev = ctx->dev;

	hw->misc = dev->reg_base[VDEC_MISC];
	hw->vld = dev->reg_base[VDEC_LD];
	hw->top = dev->reg_base[VDEC_TOP];
	hw->mc = dev->reg_base[VDEC_CM];
	hw->avld = dev->reg_base[VDEC_AD];
	hw->amv = dev->reg_base[VDEC_AV];
	hw->pp = dev->reg_base[VDEC_PP];
	hw->hevc = dev->reg_base[VDEC_HEVC_VLD];
	hw->sys = dev->vdecsys_regmap;
	hw->dev = &dev->plat_dev->dev;
}

/*
 * The VCODEC subsystem has one memory interface shared by the decoder and
 * the encoders; route it to the decoder before touching the core.
 */
int mt6765_vdec_select(struct mt6765_vdec_hw *hw)
{
	unsigned int val;
	int i;

	if (!hw->sys)
		return -ENODEV;

	for (i = 0; i < 100; i++) {
		regmap_write(hw->sys, MT6765_GCON_CODEC_SEL, MT6765_CODEC_SEL_VDEC);
		regmap_read(hw->sys, MT6765_GCON_CODEC_SEL, &val);
		if (val == MT6765_CODEC_SEL_VDEC)
			break;
	}
	if (val != MT6765_CODEC_SEL_VDEC) {
		dev_err(hw->dev, "codec select stuck at %u\n", val);
		return -EIO;
	}

	regmap_write(hw->sys, MT6765_GCON_DEC_EN, 1);
	return 0;
}

static int mt6765_vdec_vld_wait_idle(struct mt6765_vdec_hw *hw)
{
	u32 val;

	if (!(readl(hw->vld + VLD_BUSY) & VLD_BUSY_ACTIVE))
		return 0;

	return readl_poll_timeout_atomic(hw->vld + VLD_BUSY, val,
					 val & VLD_BUSY_IDLE, 1, 10000);
}

int mt6765_vdec_reset(struct mt6765_vdec_hw *hw)
{
	int ret;

	ret = mt6765_vdec_vld_wait_idle(hw);
	if (ret)
		dev_warn(hw->dev, "VLD not idle before reset\n");

	writel(0x101, hw->vld + VLD_SRST);
	writel(2, hw->misc + MISC_SYS_SEL);
	writel((readl(hw->misc + MISC_CTRL00) & 0xffc00000) | 0x801ff0,
	       hw->misc + MISC_CTRL00);
	writel(0x1f7, hw->misc + MISC_SPEC_CON);
	writel(0x53e30182, hw->misc + MISC_FUNC_CON);
	writel(0xffffffe1, hw->misc + MISC_CTRL178);
	writel(0, hw->misc + MISC_SRST);
	writel(2, hw->misc + MISC_SYS_SEL);
	writel(0, hw->vld + VLD_SRST);
	writel(1, hw->misc + MISC_DCM_CON);
	writel(0x10, hw->misc + MISC_CTRL04);
	writel(0x65ff10, hw->misc + MISC_CTRL160);

	return 0;
}

/*
 * Point the bitstream engine at @bs (@len valid bytes, followed by at least
 * MT6765_VDEC_BS_PADDING bytes of space), start reading @offset bytes in,
 * and prime the barrel shifter.
 */
int mt6765_vdec_vld_init(struct mt6765_vdec_hw *hw, dma_addr_t bs, size_t len,
			 size_t offset, dma_addr_t workbuf)
{
	u32 rptr = lower_32_bits(bs) + offset;
	u32 end = lower_32_bits(bs) + len + 0x100;
	u32 val;
	int ret;

	writel(0x40000, hw->vld + VLD_CTRL_C0);
	writel(AVLD_CTRL_DEFAULT, hw->avld + AVLD_CTRL);
	mt6765_setbits(hw->top + VLDTOP_CTRL54, BIT(0));
	writel(6, hw->mc + MC_CTRL24);
	writel((rptr >> 6) & GENMASK(25, 0), hw->vld + VLD_RING_START);
	writel((end >> 6) & GENMASK(25, 0), hw->vld + VLD_RING_END);
	mt6765_setbits(hw->vld + VLD_FIFO_CTRL, VLD_FIFO_CTRL_BIT28);
	writel(lower_32_bits(workbuf), hw->top + VLDTOP_BS_WORKBUF);
	writel(1, hw->avld + AVLD_SHIFTER_HOLD);
	writel(0, hw->avld + AVLD_SHIFTER_HOLD);

	ret = mt6765_vdec_vld_wait_idle(hw);
	if (ret)
		return ret;

	mt6765_setbits(hw->vld + VLD_WPTR, BIT(0));
	writel(rptr, hw->vld + VLD_RPTR);
	writel(end, hw->vld + VLD_WPTR);
	writel(1, hw->avld + AVLD_SHIFTER_HOLD);
	writel(0x100, hw->vld + VLD_SRST);
	writel(0, hw->vld + VLD_SRST);
	writel(0, hw->vld + VLD_CTRL_CC);
	writel(VLD_PROC_FETCH_START, hw->vld + VLD_PROC);

	ret = readl_poll_timeout_atomic(hw->vld + VLD_FETCH_STATUS, val,
					val & VLD_FETCH_DONE, 1, 10000);
	if (ret) {
		dev_err(hw->dev, "bitstream fetch timeout\n");
		return ret;
	}

	writel(VLD_PROC_SHIFTER_INIT, hw->vld + VLD_PROC);
	writel(0, hw->avld + AVLD_SHIFTER_HOLD);
	/* Latch the first word into the shifter. */
	readl(hw->avld + AVLD_BS_PEEK);

	return 0;
}

/* Read @n (1..32) bits from the bitstream. */
u32 mt6765_vdec_bits(struct mt6765_vdec_hw *hw, unsigned int n)
{
	u32 val;

	if (WARN_ON(!n || n > 32))
		return 0;

	val = readl(hw->avld + AVLD_BS_PEEK);
	/* Reading window register n advances the shifter by n bits. */
	readl(hw->avld + AVLD_BS_SHIFT(n));

	return n == 32 ? val : val >> (32 - n);
}

void mt6765_vdec_skip(struct mt6765_vdec_hw *hw, unsigned int n)
{
	while (n) {
		unsigned int step = min(n, 32U);

		readl(hw->avld + AVLD_BS_SHIFT(step));
		n -= step;
	}
}

u32 mt6765_vdec_ue(struct mt6765_vdec_hw *hw)
{
	return readl(hw->avld + AVLD_UE);
}

s32 mt6765_vdec_se(struct mt6765_vdec_hw *hw)
{
	return (s32)readl(hw->avld + AVLD_SE);
}

/*
 * Scaling lists go through an indirect port. @idx 0..5 are the 4x4 lists
 * (16 coefficients), 6 and 7 the intra/inter luma 8x8 lists (64
 * coefficients), all in raster order as in the V4L2 scaling matrix control.
 * The first coefficient sits in the top byte of each word.
 */
void mt6765_vdec_write_scaling_list(struct mt6765_vdec_hw *hw, unsigned int idx,
				    const u8 *coeffs)
{
	unsigned int base, words, i;

	if (idx < 6) {
		base = idx * 16;
		words = 4;
	} else {
		base = idx == 6 ? 0x60 : idx * 16 + 0x30;
		words = 16;
	}

	for (i = 0; i < words; i++) {
		u32 word = get_unaligned_be32(coeffs + 4 * i);

		writel(0x200 + base + 4 * i, hw->vld + VLD_SCL_ADDR);
		writel(word, hw->vld + VLD_SCL_DATA);
		writel(0x100 + base + 4 * i, hw->vld + VLD_SCL_ADDR);
	}
}

/* Wait for a self-clearing trigger register to report completion. */
int mt6765_vdec_poll_set(struct mt6765_vdec_hw *hw, void __iomem *reg)
{
	u32 val;

	return readl_poll_timeout_atomic(reg, val, val, 1, 1500);
}

/* Stop the core at a safe point (used on timeout or error). */
void mt6765_vdec_break(struct mt6765_vdec_hw *hw)
{
	u32 val;

	mt6765_setbits(hw->misc + MISC_BREAK, BIT(0));
	if (readl_poll_timeout_atomic(hw->misc + MISC_BREAK_STATUS, val,
				      (val & 0x11) == 0x11, 1, 10000))
		dev_warn(hw->dev, "break did not complete\n");

	writel(0x101, hw->vld + VLD_SRST);
	writel(0, hw->vld + VLD_SRST);
}
