// SPDX-License-Identifier: GPL-2.0
/*
 * HEVC stateless decoding on MT6765.
 *
 * MT6765 has no video co-processor, so this backend programs the decoder
 * core directly. Userspace supplies SPS, PPS, scaling matrix and decode
 * parameters (frame based, Annex-B). The first slice segment header of each
 * picture is walked with the HEVC barrel shifter; the hardware itself parses
 * ref_pic_lists_modification(), pred_weight_table() and the headers of the
 * remaining slice segments, and decodes the whole picture in one run.
 *
 * Status: bring-up code. Main profile only (8-bit 4:2:0).
 */

#include <linux/iopoll.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "../mtk_vcodec_dec.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../vdec_drv_base.h"
#include "../vdec_drv_if.h"
#include "vdec_mt6765_hw.h"

/* Picture ids are 5 bits wide and 0 means "none": capture index + 1. */
#define MT6765_HEVC_MAX_CAP_BUFS	31
#define MT6765_HEVC_LIST_LEN		16
#define MT6765_HEVC_ALIGN		64
#define MT6765_HEVC_MAX_SIZE		4096
#define MT6765_HEVC_MAX_TILE_COLS	20
#define MT6765_HEVC_MAX_TILE_ROWS	22
#define MT6765_HEVC_TILE_MAP_WORDS	16
#define MT6765_HEVC_MAX_SEARCHES	32

/* Appended after the access unit: 00 00 00 01 ff stops the core. */
#define MT6765_HEVC_BS_TAIL_LEN		5
/* The core prefetches this far past the end of the data. */
#define MT6765_HEVC_BS_PADDING		0x200

/* HEVC_VLD */
#define HEVLD_BS_PEEK			0x000
#define HEVLD_BS_SHIFT(n)		(4 * (n))
#define HEVLD_CTRL84			0x84
#define HEVLD_CTRL84_SC_SEARCH		BIT(4)
#define HEVLD_CTRL84_BITPOS(v)		(((v) >> 8) & 0x7)
#define HEVLD_BITCNT			0x88
#define HEVLD_BITCNT_RESET		BIT(8)
#define HEVLD_DEC_START			0x90
#define HEVLD_TRIGGER			0x94
#define HEVLD_TRIG_PRED_WEIGHT		BIT(0)
#define HEVLD_TRIG_RPL_MOD		BIT(4)
#define HEVLD_TRIG_SC_SEARCH		BIT(8)
#define HEVLD_UE			0x98
#define HEVLD_SE			0x9c
#define HEVLD_SPS0			0xa0
#define HEVLD_SPS1			0xa4
#define HEVLD_SPS2			0xa8
#define HEVLD_PPS0			0xac
#define HEVLD_PPS1			0xb0
#define HEVLD_PPS_TILES			0xb4
#define HEVLD_PPS_DBK			0xb8
#define HEVLD_SHDR0			0xbc
#define HEVLD_SHDR1			0xc0
#define HEVLD_SHDR2			0xc4
#define HEVLD_SHDR_RPS			0xc8
#define HEVLD_NUM_PIC_TOTAL		0xcc
#define HEVLD_BS_SIZE			0xd0
#define HEVLD_EC_CTRL			0xd4
#define HEVLD_ERR_MASK			0xe0
#define HEVLD_ERR_STATUS0		0xe4
#define HEVLD_ERR_STATUS1		0xe8
#define HEVLD_NAL_CTRL			0xf4
#define HEVLD_LCU_POS			0x12c
#define HEVLD_TILE_COL_MAP(i)		(0x140 + 4 * (i))
#define HEVLD_TILE_ROW_MAP(i)		(0x180 + 4 * (i))
#define HEVLD_TILE_COL_MAP_HI		0x1c0
#define HEVLD_TILE_ROW_MAP_HI		0x1d0
#define HEVLD_PIC_DONE			0x278
#define HEVLD_PIC_DONE_BIT		BIT(31)

#define HEVLD_ERR_MASK_DEFAULT		0xfffefffb
#define HEVLD_EC_CTRL_DEFAULT		0x04011d01
#define HEVLD_NAL_CTRL_DEFAULT		0xffff0015

/* VLD_TOP */
#define VLDTOP_PIC_CTB_SIZE		0x94

/* MC */
#define MC_HEVC_L0_Y(i)			MC_B0_LIST_Y(i)
#define MC_HEVC_L1_Y(i)			MC_B1_LIST_Y(i)
#define MC_CUR_C_OFFSET			0x934
#define MC_UFO_CTRL			0xa60
#define MC_CTRLAF8			0xaf8
#define MC_CTRLB5C			0xb5c
#define MC_HEVC_L0_C(i)			(0xbe0 + 4 * (i))
#define MC_HEVC_L1_C(i)			(0xc60 + 4 * (i))
#define MC_HIGH_BIT_DEPTH		0xcec

/* AVC_MV, shared with HEVC */
#define HMV_L0_MV(i)			(4 * (i))
#define HMV_L1_MV(i)			(0x40 + 4 * (i))
#define HMV_CUR_MV			0x20c
#define HMV_NEAREST_L0			0x210
#define HMV_NO_BACKWARD_PRED		0x320
#define HMV_LT_FLAGS			0x324
#define HMV_LT_IDS(i)			(0x328 + 4 * (i))
#define HMV_L0_INFO(i)			(0x338 + 4 * (i))
#define HMV_L1_INFO(i)			(0x378 + 4 * (i))
#define HMV_INFO(id, poc_diff)		((((id) << 8) & 0x1f00) | ((poc_diff) & 0xff))

/* PP */
#define PP_CTRL40			0x40
#define PP_CTRL40_DEFAULT		0xf011
#define PP_SRAM_OFF(i)			(0xb4 + 4 * (i))
#define PP_SCL_WRITE			0x504
#define PP_SCL_ENABLE			0x630
#define PP_SCL_DC(i)			(0x634 + 4 * (i))
#define PP_SRAM_OFF2(i)			(0xb04 + 4 * (i))
#define PP_HIGH_BIT_DEPTH0		0xb8c
#define PP_HIGH_BIT_DEPTH1		0xb90
#define PP_SRAM_TOTAL			0xc00

#define PP_SRAM_UNITS			0x80a

enum mt6765_hevc_nal_type {
	HEVC_NAL_RSV_VCL_N10 = 10,
	HEVC_NAL_BLA_W_LP = 16,
	HEVC_NAL_IDR_W_RADL = 19,
	HEVC_NAL_IDR_N_LP = 20,
	HEVC_NAL_CRA_NUT = 21,
	HEVC_NAL_RSV_IRAP_23 = 23,
};

enum mt6765_hevc_slice_type {
	HEVC_SLICE_B = 0,
	HEVC_SLICE_P = 1,
	HEVC_SLICE_I = 2,
};

/* Fields of the first slice segment header that the driver has to provide. */
struct mt6765_hevc_shdr {
	u32 slice_type;
	bool sao_luma;
	bool sao_chroma;
	bool temporal_mvp;
	bool mvd_l1_zero;
	bool cabac_init;
	bool collocated_from_l0;
	bool deblocking_disabled;
	bool lf_across_slices;
	u32 num_ref_idx[2];		/* active entries, 0 if unused */
	u32 collocated_ref_idx;
	u32 max_num_merge_cand;
	s32 qp_y;
	s32 cb_qp_offset;
	s32 cr_qp_offset;
	s32 beta_offset_div2;
	s32 tc_offset_div2;
	u32 ref_rps_num_delta_pocs;	/* inter RPS prediction only */
	u32 rps_num_delta_pocs;		/* explicit RPS in the slice header only */
	u32 num_long_term_sps;
	u32 num_long_term_pics;
};

struct mt6765_hevc_ref {
	u32 y;
	u32 c;
	u32 mv;
	u32 id;
	s32 poc;
	bool long_term;
};

struct vdec_hevc_mt6765_inst {
	struct mtk_vcodec_dec_ctx *ctx;
	struct mt6765_vdec_hw hw;

	/* Co-located MV buffers, one per capture buffer index. */
	struct mtk_vcodec_mem mv_buf[MT6765_HEVC_MAX_CAP_BUFS];
	size_t mv_buf_size;

	/* Distance from luma to chroma, identical for every capture buffer. */
	u32 chroma_offset;

	/* Used while the scaling matrix control has never been set. */
	struct v4l2_ctrl_hevc_scaling_matrix default_sm;

	unsigned int log2_ctb;
	unsigned int width_ctbs;
	unsigned int height_ctbs;
	unsigned int num_pics;
};

/* Default scaling lists (H.265 table 7-6), in up-right diagonal order. */
static const u8 mt6765_hevc_default_intra_8x8[64] = {
	16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 17, 16, 17, 16, 17, 18,
	17, 18, 18, 17, 18, 21, 19, 20, 21, 20, 19, 21, 24, 22, 22, 24,
	24, 22, 22, 24, 25, 25, 27, 30, 27, 25, 25, 29, 31, 35, 35, 31,
	29, 36, 41, 44, 41, 36, 47, 54, 54, 47, 65, 70, 65, 88, 88, 115,
};

static const u8 mt6765_hevc_default_inter_8x8[64] = {
	16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 17, 17, 17, 17, 17, 18,
	18, 18, 18, 18, 18, 20, 20, 20, 20, 20, 20, 20, 24, 24, 24, 24,
	24, 24, 24, 24, 25, 25, 25, 25, 25, 25, 25, 28, 28, 28, 28, 28,
	28, 33, 33, 33, 33, 33, 41, 41, 41, 41, 54, 54, 54, 71, 71, 91,
};

static bool vdec_hevc_mt6765_is_vcl(u32 type)
{
	return type < HEVC_NAL_RSV_VCL_N10 ||
	       (type >= HEVC_NAL_BLA_W_LP && type <= HEVC_NAL_CRA_NUT);
}

static void *vdec_hevc_mt6765_ctrl(struct mtk_vcodec_dec_ctx *ctx, u32 id)
{
	struct v4l2_ctrl *ctrl = v4l2_ctrl_find(&ctx->ctrl_hdl, id);

	return ctrl ? ctrl->p_cur.p : NULL;
}

static int vdec_hevc_mt6765_alloc(struct vdec_hevc_mt6765_inst *inst,
				  struct mtk_vcodec_mem *mem, size_t size)
{
	if (mem->va && mem->size >= size)
		return 0;
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);

	mem->size = size;
	return mtk_vcodec_mem_alloc(inst->ctx, mem);
}

static void vdec_hevc_mt6765_free_mv(struct vdec_hevc_mt6765_inst *inst)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(inst->mv_buf); i++)
		if (inst->mv_buf[i].va)
			mtk_vcodec_mem_free(inst->ctx, &inst->mv_buf[i]);
	inst->mv_buf_size = 0;
}

static struct mtk_vcodec_mem *
vdec_hevc_mt6765_mv_buf(struct vdec_hevc_mt6765_inst *inst, unsigned int index)
{
	struct mtk_vcodec_mem *mem;

	if (index >= ARRAY_SIZE(inst->mv_buf))
		return NULL;

	mem = &inst->mv_buf[index];
	if (vdec_hevc_mt6765_alloc(inst, mem, inst->mv_buf_size))
		return NULL;

	return mem;
}

static void vdec_hevc_mt6765_default_scaling(struct v4l2_ctrl_hevc_scaling_matrix *sm)
{
	u8 intra[64], inter[64];
	int i = 0, x = 0, y = 0, k;

	/* Up-right diagonal scan of an 8x8 block (H.265 6.5.3). */
	while (i < 64) {
		while (y >= 0) {
			if (x < 8 && y < 8) {
				intra[y * 8 + x] = mt6765_hevc_default_intra_8x8[i];
				inter[y * 8 + x] = mt6765_hevc_default_inter_8x8[i];
				i++;
			}
			y--;
			x++;
		}
		y = x;
		x = 0;
	}

	memset(sm, 16, sizeof(*sm));
	for (k = 0; k < 6; k++) {
		memcpy(sm->scaling_list_8x8[k], k < 3 ? intra : inter, 64);
		memcpy(sm->scaling_list_16x16[k], k < 3 ? intra : inter, 64);
	}
	memcpy(sm->scaling_list_32x32[0], intra, 64);
	memcpy(sm->scaling_list_32x32[1], inter, 64);
}

static int vdec_hevc_mt6765_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_hevc_mt6765_inst *inst;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	mt6765_vdec_hw_get(&inst->hw, ctx);
	if (!inst->hw.hevc) {
		mtk_vdec_err(ctx, "no HEVC_VLD register block in the devicetree");
		kfree(inst);
		return -ENODEV;
	}
	vdec_hevc_mt6765_default_scaling(&inst->default_sm);

	ctx->drv_handle = inst;
	return 0;
}

static void vdec_hevc_mt6765_deinit(void *h_vdec)
{
	struct vdec_hevc_mt6765_inst *inst = h_vdec;

	vdec_hevc_mt6765_free_mv(inst);
	kfree(inst);
}

/* Barrel shifter: the hardware removes emulation prevention bytes. */
static u32 vdec_hevc_mt6765_bits(struct mt6765_vdec_hw *hw, unsigned int n)
{
	u32 val;

	if (WARN_ON(!n || n > 31))
		return 0;

	val = readl(hw->hevc + HEVLD_BS_PEEK);
	/* Reading window register n advances the shifter by n bits. */
	readl(hw->hevc + HEVLD_BS_SHIFT(n));

	return val >> (32 - n);
}

static void vdec_hevc_mt6765_skip(struct mt6765_vdec_hw *hw, u32 n)
{
	while (n) {
		unsigned int step = min(n, 16U);

		readl(hw->hevc + HEVLD_BS_SHIFT(step));
		n -= step;
	}
}

static u32 vdec_hevc_mt6765_ue(struct mt6765_vdec_hw *hw)
{
	return readl(hw->hevc + HEVLD_UE);
}

static s32 vdec_hevc_mt6765_se(struct mt6765_vdec_hw *hw)
{
	return (s32)readl(hw->hevc + HEVLD_SE);
}

/* Start a self-clearing parse/search operation and wait for it. */
static int vdec_hevc_mt6765_trigger(struct mt6765_vdec_hw *hw, u32 op)
{
	u32 val;

	writel(op, hw->hevc + HEVLD_TRIGGER);
	return readl_poll_timeout_atomic(hw->hevc + HEVLD_TRIGGER, val,
					 !(val & op), 1, 10000);
}

static int vdec_hevc_mt6765_vld_wait_idle(struct mt6765_vdec_hw *hw)
{
	u32 val;

	if (!(readl(hw->vld + VLD_BUSY) & VLD_BUSY_ACTIVE))
		return 0;

	return readl_poll_timeout_atomic(hw->vld + VLD_BUSY, val,
					 val & VLD_BUSY_IDLE, 1, 10000);
}

static void vdec_hevc_mt6765_reset(struct mt6765_vdec_hw *hw)
{
	if (vdec_hevc_mt6765_vld_wait_idle(hw))
		dev_warn(hw->dev, "VLD not idle before reset\n");

	writel(0x101, hw->vld + VLD_SRST);
	writel(0, hw->misc + MISC_SRST);
	writel(0xff, hw->misc + MISC_SPEC_CON);
	writel(0x77e30182, hw->misc + MISC_FUNC_CON);
	writel(0x60, hw->misc + MISC_CTRL178);
	writel(2, hw->misc + MISC_SYS_SEL);
	writel(0, hw->vld + VLD_SRST);
	writel(1, hw->misc + MISC_DCM_CON);
	writel(0x100, hw->misc + MISC_CTRL04);
}

/*
 * Point the bitstream engine at @bs (@len valid bytes, followed by at least
 * MT6765_HEVC_BS_PADDING bytes of space) and prime the barrel shifter at
 * the 16-byte boundary at or before @offset. The start code search below
 * moves on to the slice from there.
 */
static int vdec_hevc_mt6765_vld_init(struct mt6765_vdec_hw *hw, dma_addr_t bs,
				     size_t len, size_t offset)
{
	u32 start = lower_32_bits(bs);
	u32 rptr = start + ALIGN_DOWN(offset, 16);
	u32 end = start + len + MT6765_HEVC_BS_PADDING;
	u32 val;
	int ret;

	writel(1, hw->hevc + HEVLD_CTRL84);
	writel(VLD_FIFO_CTRL_BIT28, hw->vld + VLD_FIFO_CTRL);
	writel((start >> 6) & GENMASK(25, 0), hw->vld + VLD_RING_START);
	writel(end >> 6, hw->vld + VLD_RING_END);

	ret = vdec_hevc_mt6765_vld_wait_idle(hw);
	if (ret)
		return ret;

	writel(rptr, hw->vld + VLD_RPTR);
	writel(end & ~0x3f, hw->vld + VLD_WPTR);
	writel(0x100, hw->vld + VLD_SRST);
	writel(0, hw->vld + VLD_SRST);
	writel(VLD_PROC_FETCH_START, hw->vld + VLD_PROC);

	ret = readl_poll_timeout_atomic(hw->vld + VLD_FETCH_STATUS, val,
					val & VLD_FETCH_DONE, 1, 10000);
	if (ret) {
		dev_err(hw->dev, "bitstream fetch timeout\n");
		return ret;
	}

	writel(VLD_PROC_SHIFTER_INIT, hw->vld + VLD_PROC);
	/* Latch the first word into the shifter. */
	readl(hw->hevc + HEVLD_BS_PEEK);

	return 0;
}

/* Offset of the start code of the first slice segment of the picture. */
static int vdec_hevc_mt6765_find_slice(const u8 *data, size_t size, u32 *nal_type)
{
	size_t i;

	for (i = 0; i + 5 < size; i++) {
		u32 type;

		if (data[i] || data[i + 1] || data[i + 2] != 1)
			continue;

		type = (data[i + 3] >> 1) & 0x3f;
		/* first_slice_segment_in_pic_flag follows the NAL header */
		if (vdec_hevc_mt6765_is_vcl(type) && (data[i + 5] & 0x80)) {
			*nal_type = type;
			return i;
		}
		i += 2;
	}

	return -ENOENT;
}

/*
 * Let the hardware find the start code of the first slice segment and step
 * over the NAL unit header.
 */
static int vdec_hevc_mt6765_seek_slice(struct mt6765_vdec_hw *hw, u32 *nal_type)
{
	int i, ret;

	for (i = 0; i < MT6765_HEVC_MAX_SEARCHES; i++) {
		u32 peek = readl(hw->hevc + HEVLD_BS_PEEK);
		u32 type;

		if (peek != 1 && (peek & 0xffffff00) != 0x100) {
			mt6765_setbits(hw->hevc + HEVLD_CTRL84, HEVLD_CTRL84_SC_SEARCH);
			ret = vdec_hevc_mt6765_trigger(hw, HEVLD_TRIG_SC_SEARCH);
			if (ret) {
				dev_err(hw->dev, "start code search timeout\n");
				return ret;
			}
			peek = readl(hw->hevc + HEVLD_BS_PEEK);
			if (peek != 1 && (peek & 0xffffff00) != 0x100) {
				dev_err(hw->dev, "no start code found (%08x)\n", peek);
				return -EINVAL;
			}
		}

		/* 4-byte start code prefix */
		if (peek == 1)
			vdec_hevc_mt6765_skip(hw, 8);
		vdec_hevc_mt6765_skip(hw, 24);

		type = (vdec_hevc_mt6765_bits(hw, 16) >> 9) & 0x3f;
		if (vdec_hevc_mt6765_is_vcl(type) &&
		    (readl(hw->hevc + HEVLD_BS_PEEK) & BIT(31))) {
			*nal_type = type;
			return 0;
		}
	}

	return -EINVAL;
}

/* st_ref_pic_set(num_short_term_ref_pic_sets) of a slice segment header */
static int vdec_hevc_mt6765_parse_st_rps(struct mt6765_vdec_hw *hw,
					 const struct v4l2_ctrl_hevc_sps *sps,
					 const struct v4l2_ctrl_hevc_decode_params *dp,
					 struct mt6765_hevc_shdr *sh)
{
	u32 i, num_negative, num_positive;

	if (sps->num_short_term_ref_pic_sets &&
	    vdec_hevc_mt6765_bits(hw, 1)) {
		/* inter_ref_pic_set_prediction_flag */
		u32 count = 0;

		vdec_hevc_mt6765_ue(hw);		/* delta_idx_minus1 */
		vdec_hevc_mt6765_bits(hw, 1);		/* delta_rps_sign */
		vdec_hevc_mt6765_ue(hw);		/* abs_delta_rps_minus1 */
		for (i = 0; i <= dp->num_delta_pocs_of_ref_rps_idx; i++) {
			bool used = vdec_hevc_mt6765_bits(hw, 1);

			if (used || vdec_hevc_mt6765_bits(hw, 1))
				count++;
		}
		sh->ref_rps_num_delta_pocs = dp->num_delta_pocs_of_ref_rps_idx;
		sh->rps_num_delta_pocs = count;
		return 0;
	}

	num_negative = vdec_hevc_mt6765_ue(hw);
	num_positive = vdec_hevc_mt6765_ue(hw);
	if (num_negative + num_positive > V4L2_HEVC_DPB_ENTRIES_NUM_MAX)
		return -EINVAL;

	for (i = 0; i < num_negative + num_positive; i++) {
		vdec_hevc_mt6765_ue(hw);	/* delta_poc_s{0,1}_minus1 */
		vdec_hevc_mt6765_bits(hw, 1);	/* used_by_curr_pic_s{0,1}_flag */
	}
	sh->rps_num_delta_pocs = num_negative + num_positive;

	return 0;
}

static int vdec_hevc_mt6765_parse_lt_refs(struct mt6765_vdec_hw *hw,
					  const struct v4l2_ctrl_hevc_sps *sps,
					  struct mt6765_hevc_shdr *sh)
{
	unsigned int poc_bits = sps->log2_max_pic_order_cnt_lsb_minus4 + 4;
	u32 i;

	if (sps->num_long_term_ref_pics_sps)
		sh->num_long_term_sps = vdec_hevc_mt6765_ue(hw);
	sh->num_long_term_pics = vdec_hevc_mt6765_ue(hw);
	if (sh->num_long_term_sps > sps->num_long_term_ref_pics_sps ||
	    sh->num_long_term_sps + sh->num_long_term_pics > 32)
		return -EINVAL;

	for (i = 0; i < sh->num_long_term_sps + sh->num_long_term_pics; i++) {
		if (i < sh->num_long_term_sps) {
			if (sps->num_long_term_ref_pics_sps > 1)
				vdec_hevc_mt6765_bits(hw, order_base_2(sps->num_long_term_ref_pics_sps));
		} else {
			vdec_hevc_mt6765_bits(hw, poc_bits);	/* poc_lsb_lt */
			vdec_hevc_mt6765_bits(hw, 1);	/* used_by_curr_pic_lt_flag */
		}
		if (vdec_hevc_mt6765_bits(hw, 1))	/* delta_poc_msb_present_flag */
			vdec_hevc_mt6765_ue(hw);	/* delta_poc_msb_cycle_lt */
	}

	return 0;
}

static u32 vdec_hevc_mt6765_num_pic_total(const struct v4l2_ctrl_hevc_decode_params *dp)
{
	return dp->num_poc_st_curr_before + dp->num_poc_st_curr_after +
	       dp->num_poc_lt_curr;
}

static u32 vdec_hevc_mt6765_num_pic_total_reg(u32 n)
{
	return (n & 0xf) | (order_base_2(n) & 0x7) << 4;
}

/*
 * Walk the first slice segment header with the hardware readers, up to the
 * start of the slice data.
 */
static int vdec_hevc_mt6765_parse_shdr(struct vdec_hevc_mt6765_inst *inst,
				       const struct v4l2_ctrl_hevc_sps *sps,
				       const struct v4l2_ctrl_hevc_pps *pps,
				       const struct v4l2_ctrl_hevc_decode_params *dp,
				       u32 nal_type, struct mt6765_hevc_shdr *sh)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	u32 pic_size_bits = order_base_2(inst->width_ctbs * inst->height_ctbs);
	bool idr = nal_type == HEVC_NAL_IDR_W_RADL || nal_type == HEVC_NAL_IDR_N_LP;
	bool sao = sps->flags & V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET;
	u32 num_pic_total = vdec_hevc_mt6765_num_pic_total(dp);
	bool override = false;
	u32 i, n, val;
	int ret;

	mt6765_setbits(hw->hevc + HEVLD_BITCNT, HEVLD_BITCNT_RESET);
	mt6765_clrbits(hw->hevc + HEVLD_BITCNT, HEVLD_BITCNT_RESET);

	if (!vdec_hevc_mt6765_bits(hw, 1))	/* first_slice_segment_in_pic_flag */
		return -EINVAL;
	if (nal_type >= HEVC_NAL_BLA_W_LP && nal_type <= HEVC_NAL_RSV_IRAP_23)
		vdec_hevc_mt6765_bits(hw, 1);	/* no_output_of_prior_pics_flag */
	vdec_hevc_mt6765_ue(hw);		/* slice_pic_parameter_set_id */

	/* The first segment is never dependent and has no address. */
	if (pps->num_extra_slice_header_bits)
		vdec_hevc_mt6765_skip(hw, pps->num_extra_slice_header_bits);

	sh->slice_type = vdec_hevc_mt6765_ue(hw);
	if (sh->slice_type > HEVC_SLICE_I)
		return -EINVAL;
	if (pps->flags & V4L2_HEVC_PPS_FLAG_OUTPUT_FLAG_PRESENT)
		vdec_hevc_mt6765_bits(hw, 1);	/* pic_output_flag */

	writel((pic_size_bits & 0x1f) << 20 | (sh->slice_type & 0x3) << 28 |
	       (idr ? BIT(31) : 0), hw->hevc + HEVLD_SHDR0);

	if (!idr) {
		vdec_hevc_mt6765_bits(hw, sps->log2_max_pic_order_cnt_lsb_minus4 + 4);

		if (!vdec_hevc_mt6765_bits(hw, 1)) {
			/* short_term_ref_pic_set_sps_flag == 0 */
			ret = vdec_hevc_mt6765_parse_st_rps(hw, sps, dp, sh);
			if (ret)
				return ret;
		} else if (sps->num_short_term_ref_pic_sets > 1) {
			vdec_hevc_mt6765_bits(hw, order_base_2(sps->num_short_term_ref_pic_sets));
		}

		if (sps->flags & V4L2_HEVC_SPS_FLAG_LONG_TERM_REF_PICS_PRESENT) {
			ret = vdec_hevc_mt6765_parse_lt_refs(hw, sps, sh);
			if (ret)
				return ret;
		}

		if (sps->flags & V4L2_HEVC_SPS_FLAG_SPS_TEMPORAL_MVP_ENABLED)
			sh->temporal_mvp = vdec_hevc_mt6765_bits(hw, 1);
	}

	if (sao) {
		sh->sao_luma = vdec_hevc_mt6765_bits(hw, 1);
		sh->sao_chroma = vdec_hevc_mt6765_bits(hw, 1);
	}

	sh->collocated_from_l0 = true;
	sh->max_num_merge_cand = 5;
	if (sh->slice_type != HEVC_SLICE_I) {
		bool b = sh->slice_type == HEVC_SLICE_B;
		bool weighted;

		sh->num_ref_idx[0] = pps->num_ref_idx_l0_default_active_minus1 + 1;
		if (b)
			sh->num_ref_idx[1] = pps->num_ref_idx_l1_default_active_minus1 + 1;
		if (vdec_hevc_mt6765_bits(hw, 1)) {
			sh->num_ref_idx[0] = vdec_hevc_mt6765_ue(hw) + 1;
			if (b)
				sh->num_ref_idx[1] = vdec_hevc_mt6765_ue(hw) + 1;
		}
		if (sh->num_ref_idx[0] > 15 || sh->num_ref_idx[1] > 15)
			return -EINVAL;
		if (!num_pic_total)
			return -EINVAL;

		writel(((sh->num_ref_idx[1] - 1) & 0xf) << 4 |
		       ((sh->num_ref_idx[0] - 1) & 0xf),
		       hw->hevc + HEVLD_SHDR2);

		if ((pps->flags & V4L2_HEVC_PPS_FLAG_LISTS_MODIFICATION_PRESENT) &&
		    num_pic_total > 1) {
			/* The hardware parses ref_pic_lists_modification(). */
			writel(vdec_hevc_mt6765_num_pic_total_reg(num_pic_total),
			       hw->hevc + HEVLD_NUM_PIC_TOTAL);
			ret = vdec_hevc_mt6765_trigger(hw, HEVLD_TRIG_RPL_MOD);
			if (ret)
				return ret;
		}

		if (b)
			sh->mvd_l1_zero = vdec_hevc_mt6765_bits(hw, 1);
		if (pps->flags & V4L2_HEVC_PPS_FLAG_CABAC_INIT_PRESENT)
			sh->cabac_init = vdec_hevc_mt6765_bits(hw, 1);
		if (sh->temporal_mvp) {
			if (b)
				sh->collocated_from_l0 = vdec_hevc_mt6765_bits(hw, 1);
			n = sh->num_ref_idx[sh->collocated_from_l0 ? 0 : 1];
			if (n > 1)
				sh->collocated_ref_idx = vdec_hevc_mt6765_ue(hw);
		}

		weighted = b ? pps->flags & V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED :
			       pps->flags & V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED;
		if (weighted) {
			/* ... and pred_weight_table(). */
			ret = vdec_hevc_mt6765_trigger(hw, HEVLD_TRIG_PRED_WEIGHT);
			if (ret)
				return ret;
		}

		val = vdec_hevc_mt6765_ue(hw);	/* five_minus_max_num_merge_cand */
		if (val > 4)
			return -EINVAL;
		sh->max_num_merge_cand = 5 - val;
	}

	sh->qp_y = 26 + pps->init_qp_minus26 + vdec_hevc_mt6765_se(hw);
	if (pps->flags & V4L2_HEVC_PPS_FLAG_PPS_SLICE_CHROMA_QP_OFFSETS_PRESENT) {
		sh->cb_qp_offset = vdec_hevc_mt6765_se(hw);
		sh->cr_qp_offset = vdec_hevc_mt6765_se(hw);
	}

	if ((pps->flags & V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT) &&
	    (pps->flags & V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_OVERRIDE_ENABLED))
		override = vdec_hevc_mt6765_bits(hw, 1);
	if (override) {
		sh->deblocking_disabled = vdec_hevc_mt6765_bits(hw, 1);
		if (!sh->deblocking_disabled) {
			sh->beta_offset_div2 = vdec_hevc_mt6765_se(hw);
			sh->tc_offset_div2 = vdec_hevc_mt6765_se(hw);
		}
	} else {
		sh->deblocking_disabled =
			pps->flags & V4L2_HEVC_PPS_FLAG_PPS_DISABLE_DEBLOCKING_FILTER;
		sh->beta_offset_div2 = pps->pps_beta_offset_div2;
		sh->tc_offset_div2 = pps->pps_tc_offset_div2;
	}

	sh->lf_across_slices =
		pps->flags & V4L2_HEVC_PPS_FLAG_PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED;
	if (sh->lf_across_slices &&
	    (sh->sao_luma || sh->sao_chroma || !sh->deblocking_disabled))
		sh->lf_across_slices = vdec_hevc_mt6765_bits(hw, 1);

	if (pps->flags & (V4L2_HEVC_PPS_FLAG_TILES_ENABLED |
			  V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED)) {
		n = vdec_hevc_mt6765_ue(hw);	/* num_entry_point_offsets */
		if (n > inst->width_ctbs * inst->height_ctbs)
			return -EINVAL;
		if (n) {
			val = vdec_hevc_mt6765_ue(hw) + 1;
			if (val > 32)
				return -EINVAL;
			for (i = 0; i < n; i++)
				vdec_hevc_mt6765_skip(hw, val);
		}
	}

	if (pps->flags & V4L2_HEVC_PPS_FLAG_SLICE_SEGMENT_HEADER_EXTENSION_PRESENT) {
		n = vdec_hevc_mt6765_ue(hw);
		if (n > 256)
			return -EINVAL;
		vdec_hevc_mt6765_skip(hw, 8 * n);
	}

	/* byte_alignment() */
	val = HEVLD_CTRL84_BITPOS(readl(hw->hevc + HEVLD_CTRL84));
	if (val)
		vdec_hevc_mt6765_skip(hw, 8 - val);

	return 0;
}

static int vdec_hevc_mt6765_check(struct vdec_hevc_mt6765_inst *inst,
				  const struct v4l2_ctrl_hevc_sps *sps,
				  const struct v4l2_ctrl_hevc_pps *pps)
{
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	unsigned int log2_min_cb = sps->log2_min_luma_coding_block_size_minus3 + 3;
	unsigned int log2_ctb = log2_min_cb + sps->log2_diff_max_min_luma_coding_block_size;
	unsigned int log2_max_tb = sps->log2_min_luma_transform_block_size_minus2 + 2 +
				   sps->log2_diff_max_min_luma_transform_block_size;
	unsigned int w = sps->pic_width_in_luma_samples;
	unsigned int h = sps->pic_height_in_luma_samples;

	/* Main profile: 8-bit 4:2:0 into MM21. */
	if (sps->chroma_format_idc != 1 || sps->bit_depth_luma_minus8 ||
	    sps->bit_depth_chroma_minus8 ||
	    (sps->flags & V4L2_HEVC_SPS_FLAG_SEPARATE_COLOUR_PLANE))
		return -EOPNOTSUPP;

	if (log2_ctb < 4 || log2_ctb > 6 || log2_max_tb > 5 ||
	    log2_max_tb > log2_ctb)
		return -EINVAL;
	if ((sps->flags & V4L2_HEVC_SPS_FLAG_PCM_ENABLED) &&
	    sps->log2_min_pcm_luma_coding_block_size_minus3 +
	    sps->log2_diff_max_min_pcm_luma_coding_block_size > 2)
		return -EINVAL;
	if (sps->log2_max_pic_order_cnt_lsb_minus4 > 12 ||
	    sps->num_short_term_ref_pic_sets > 64 ||
	    sps->num_long_term_ref_pics_sps > 32)
		return -EINVAL;
	if (!w || !h || w > MT6765_HEVC_MAX_SIZE || h > MT6765_HEVC_MAX_SIZE)
		return -EINVAL;
	if (ALIGN(w, MT6765_HEVC_ALIGN) > ctx->picinfo.buf_w ||
	    ALIGN(h, MT6765_HEVC_ALIGN) > ctx->picinfo.buf_h) {
		mtk_vdec_err(ctx, "%ux%u does not fit the %ux%u capture buffers",
			     w, h, ctx->picinfo.buf_w, ctx->picinfo.buf_h);
		return -EINVAL;
	}

	if ((pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED) &&
	    (pps->num_tile_columns_minus1 >= MT6765_HEVC_MAX_TILE_COLS ||
	     pps->num_tile_rows_minus1 >= MT6765_HEVC_MAX_TILE_ROWS))
		return -EINVAL;
	if (pps->diff_cu_qp_delta_depth > log2_ctb - log2_min_cb)
		return -EINVAL;

	inst->log2_ctb = log2_ctb;
	inst->width_ctbs = DIV_ROUND_UP(w, 1 << log2_ctb);
	inst->height_ctbs = DIV_ROUND_UP(h, 1 << log2_ctb);

	return 0;
}

/* Number of bits of an index into @n entries, at least 1. */
static u32 vdec_hevc_mt6765_idx_bits(u32 n)
{
	return max_t(u32, order_base_2(n), 1);
}

static void vdec_hevc_mt6765_set_sps_pps(struct vdec_hevc_mt6765_inst *inst,
					 const struct v4l2_ctrl_hevc_sps *sps,
					 const struct v4l2_ctrl_hevc_pps *pps)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	u32 log2_min_cb = sps->log2_min_luma_coding_block_size_minus3 + 3;
	u32 log2_min_tb = sps->log2_min_luma_transform_block_size_minus2 + 2;
	u32 log2_max_tb = log2_min_tb + sps->log2_diff_max_min_luma_transform_block_size;
	u32 log2_min_pcm = sps->log2_min_pcm_luma_coding_block_size_minus3 + 3;
	u32 log2_max_pcm = log2_min_pcm + sps->log2_diff_max_min_pcm_luma_coding_block_size;
	u64 sf = sps->flags, pf = pps->flags;
	bool tiles = pf & V4L2_HEVC_PPS_FLAG_TILES_ENABLED;
	u32 w_ctbs = inst->width_ctbs, h_ctbs = inst->height_ctbs;
	u32 val;

	writel(((h_ctbs - 1) & 0xfff) << 16 | ((w_ctbs - 1) & 0xfff),
	       hw->top + VLDTOP_PIC_MB_SIZE);
	writel(sps->pic_width_in_luma_samples |
	       sps->pic_height_in_luma_samples << 16,
	       hw->top + VLDTOP_PIC_PIX_SIZE);
	writel((h_ctbs & 0xfff) << 16 | (w_ctbs & 0xfff),
	       hw->top + VLDTOP_PIC_CTB_SIZE);
	writel((sps->bit_depth_luma_minus8 & 0xf) |
	       (sps->bit_depth_chroma_minus8 & 0xf) << 4,
	       hw->top + VLDTOP_BIT_DEPTH);

	val = (sps->chroma_format_idc & 0x3) |
	      !!(sf & V4L2_HEVC_SPS_FLAG_PCM_ENABLED) << 2 |
	      !!(pf & V4L2_HEVC_PPS_FLAG_LISTS_MODIFICATION_PRESENT) << 3 |
	      !!(sf & V4L2_HEVC_SPS_FLAG_AMP_ENABLED) << 4 |
	      !!(sf & V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET) << 5 |
	      !!(sf & V4L2_HEVC_SPS_FLAG_PCM_LOOP_FILTER_DISABLED) << 6 |
	      !!(sf & V4L2_HEVC_SPS_FLAG_SPS_TEMPORAL_MVP_ENABLED) << 7 |
	      (sps->pcm_sample_bit_depth_luma_minus1 & 0xf) << 8 |
	      (sps->pcm_sample_bit_depth_chroma_minus1 & 0xf) << 12 |
	      (sps->num_long_term_ref_pics_sps & 0x3f) << 16 |
	      !!(sf & V4L2_HEVC_SPS_FLAG_LONG_TERM_REF_PICS_PRESENT) << 22 |
	      (sps->num_short_term_ref_pic_sets & 0x7f) << 24;
	writel(val, hw->hevc + HEVLD_SPS0);

	val = ((sps->log2_max_pic_order_cnt_lsb_minus4 + 4) & 0x1f) |
	      (vdec_hevc_mt6765_idx_bits(sps->num_short_term_ref_pic_sets) & 0x7) << 8 |
	      (vdec_hevc_mt6765_idx_bits(sps->num_long_term_ref_pics_sps) & 0x7) << 12 |
	      !!(sf & V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED) << 16;
	writel(val, hw->hevc + HEVLD_SPS1);

	val = (log2_min_cb & 0x7) |
	      (inst->log2_ctb & 0x7) << 4 |
	      (log2_min_tb & 0x7) << 8 |
	      (log2_max_tb & 0x7) << 12 |
	      (log2_min_pcm & 0x7) << 16 |
	      (log2_max_pcm & 0x7) << 20 |
	      (sps->max_transform_hierarchy_depth_inter & 0x7) << 24 |
	      (sps->max_transform_hierarchy_depth_intra & 0x7) << 28;
	writel(val, hw->hevc + HEVLD_SPS2);

	val = !!(pf & V4L2_HEVC_PPS_FLAG_SIGN_DATA_HIDING_ENABLED) |
	      !!(pf & V4L2_HEVC_PPS_FLAG_CABAC_INIT_PRESENT) << 1 |
	      !!(pf & V4L2_HEVC_PPS_FLAG_CONSTRAINED_INTRA_PRED) << 2 |
	      !!(pf & V4L2_HEVC_PPS_FLAG_TRANSFORM_SKIP_ENABLED) << 3 |
	      !!(pf & V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED) << 4 |
	      !!(pf & V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED) << 5 |
	      !!(pf & V4L2_HEVC_PPS_FLAG_OUTPUT_FLAG_PRESENT) << 6 |
	      !!(pf & V4L2_HEVC_PPS_FLAG_TRANSQUANT_BYPASS_ENABLED) << 7 |
	      !!(pf & V4L2_HEVC_PPS_FLAG_DEPENDENT_SLICE_SEGMENT_ENABLED) << 8 |
	      !!(pf & V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED) << 9 |
	      !!(pf & V4L2_HEVC_PPS_FLAG_SLICE_SEGMENT_HEADER_EXTENSION_PRESENT) << 11 |
	      (pps->num_ref_idx_l0_default_active_minus1 & 0xf) << 16 |
	      (pps->num_ref_idx_l1_default_active_minus1 & 0xf) << 20 |
	      ((pps->log2_parallel_merge_level_minus2 + 2) & 0x7) << 24 |
	      (pps->num_extra_slice_header_bits & 0x7) << 28;
	writel(val, hw->hevc + HEVLD_PPS0);

	val = !!(pf & V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED) |
	      !!(pf & V4L2_HEVC_PPS_FLAG_PPS_SLICE_CHROMA_QP_OFFSETS_PRESENT) << 1 |
	      ((inst->log2_ctb - pps->diff_cu_qp_delta_depth) & 0x7) << 4 |
	      ((pps->init_qp_minus26 + 26) & 0x7f) << 8 |
	      (pps->pps_cb_qp_offset & 0x1f) << 16 |
	      (pps->pps_cr_qp_offset & 0x1f) << 24;
	writel(val, hw->hevc + HEVLD_PPS1);

	val = tiles |
	      (tiles ? (pps->num_tile_columns_minus1 & 0x1f) << 8 |
		       (pps->num_tile_rows_minus1 & 0x1f) << 16 : 0) |
	      !!(pf & V4L2_HEVC_PPS_FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED) << 24;
	writel(val, hw->hevc + HEVLD_PPS_TILES);

	val = !!(pf & V4L2_HEVC_PPS_FLAG_PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED) |
	      !!(pf & V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT) << 1 |
	      !!(pf & V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_OVERRIDE_ENABLED) << 2 |
	      !!(pf & V4L2_HEVC_PPS_FLAG_PPS_DISABLE_DEBLOCKING_FILTER) << 3 |
	      (pps->pps_beta_offset_div2 & 0x1f) << 4 |
	      (pps->pps_tc_offset_div2 & 0x1f) << 9;
	writel(val, hw->hevc + HEVLD_PPS_DBK);
}

/*
 * Tile boundaries: one bit per CTB column (row), set on the last column
 * (row) of every tile column (row), including the picture edge.
 */
static int vdec_hevc_mt6765_tile_map(u32 *map, unsigned int count,
				     const u8 *size_minus1, bool uniform,
				     unsigned int total)
{
	unsigned int i, size, end = 0;

	memset(map, 0, MT6765_HEVC_TILE_MAP_WORDS * sizeof(*map));
	if (count > total)
		return -EINVAL;

	for (i = 0; i < count; i++) {
		if (uniform)
			size = (i + 1) * total / count - i * total / count;
		else if (i < count - 1)
			size = size_minus1[i] + 1;
		else
			size = total - end;

		if (!size || end + size > total)
			return -EINVAL;
		end += size;
		if (end - 1 >= MT6765_HEVC_TILE_MAP_WORDS * 32)
			return -EINVAL;
		map[(end - 1) / 32] |= BIT((end - 1) % 32);
	}

	return end == total ? 0 : -EINVAL;
}

static int vdec_hevc_mt6765_set_tiles(struct vdec_hevc_mt6765_inst *inst,
				      const struct v4l2_ctrl_hevc_pps *pps)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	bool tiles = pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED;
	bool uniform = pps->flags & V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING;
	u32 cols[MT6765_HEVC_TILE_MAP_WORDS], rows[MT6765_HEVC_TILE_MAP_WORDS];
	int i, ret;

	ret = vdec_hevc_mt6765_tile_map(cols, tiles ? pps->num_tile_columns_minus1 + 1 : 1,
					pps->column_width_minus1, uniform,
					inst->width_ctbs);
	if (ret)
		return ret;
	ret = vdec_hevc_mt6765_tile_map(rows, tiles ? pps->num_tile_rows_minus1 + 1 : 1,
					pps->row_height_minus1, uniform,
					inst->height_ctbs);
	if (ret)
		return ret;

	for (i = 0; i < MT6765_HEVC_TILE_MAP_WORDS; i++) {
		writel(cols[i], hw->hevc + HEVLD_TILE_COL_MAP(i));
		writel(rows[i], hw->hevc + HEVLD_TILE_ROW_MAP(i));
	}
	writel(0, hw->hevc + HEVLD_TILE_COL_MAP_HI);
	writel(0, hw->hevc + HEVLD_TILE_ROW_MAP_HI);

	return 0;
}

static void vdec_hevc_mt6765_scl_word(struct mt6765_vdec_hw *hw, u32 *addr,
				      const u8 *c, unsigned int stride)
{
	writel((*addr)++, hw->vld + VLD_SCL_ADDR);
	writel(c[0] | c[stride] << 8 | c[2 * stride] << 16 | c[3 * stride] << 24,
	       hw->vld + VLD_SCL_DATA);
}

/* One raster-order list: column by column, four rows per word. */
static void vdec_hevc_mt6765_scl_list(struct mt6765_vdec_hw *hw, u32 *addr,
				      const u8 *list, unsigned int size)
{
	unsigned int x, y;

	for (x = 0; x < size; x++)
		for (y = 0; y < size; y += 4)
			vdec_hevc_mt6765_scl_word(hw, addr, &list[y * size + x], size);
}

static void vdec_hevc_mt6765_set_scaling(struct vdec_hevc_mt6765_inst *inst,
					const struct v4l2_ctrl_hevc_sps *sps,
					const struct v4l2_ctrl_hevc_scaling_matrix *sm)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	bool enabled = sps->flags & V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED;
	u32 addr = 0;
	int i;

	writel(enabled, hw->pp + PP_SCL_ENABLE);
	if (!enabled)
		return;

	/*
	 * Scaling factors are never 0: an all-zero control was never set, so
	 * the lists default as when no scaling_list_data() is present.
	 */
	if (!sm->scaling_list_4x4[0][0])
		sm = &inst->default_sm;

	writel(sm->scaling_list_dc_coef_16x16[0] |
	       sm->scaling_list_dc_coef_16x16[1] << 8 |
	       sm->scaling_list_dc_coef_16x16[2] << 16 |
	       sm->scaling_list_dc_coef_16x16[3] << 24,
	       hw->pp + PP_SCL_DC(0));
	writel(sm->scaling_list_dc_coef_16x16[4] |
	       sm->scaling_list_dc_coef_16x16[5] << 8 |
	       sm->scaling_list_dc_coef_32x32[0] << 16 |
	       sm->scaling_list_dc_coef_32x32[1] << 24,
	       hw->pp + PP_SCL_DC(1));

	writel(1, hw->pp + PP_SCL_WRITE);
	for (i = 0; i < 6; i++)
		vdec_hevc_mt6765_scl_list(hw, &addr, sm->scaling_list_4x4[i], 4);
	for (i = 0; i < 6; i++)
		vdec_hevc_mt6765_scl_list(hw, &addr, sm->scaling_list_8x8[i], 8);
	for (i = 0; i < 6; i++)
		vdec_hevc_mt6765_scl_list(hw, &addr, sm->scaling_list_16x16[i], 8);
	for (i = 0; i < 2; i++)
		vdec_hevc_mt6765_scl_list(hw, &addr, sm->scaling_list_32x32[i], 8);
	writel(0, hw->pp + PP_SCL_WRITE);
}

static int vdec_hevc_mt6765_get_ref(struct vdec_hevc_mt6765_inst *inst,
				    const struct v4l2_ctrl_hevc_decode_params *dp,
				    unsigned int idx, struct mt6765_hevc_ref *ref)
{
	const struct v4l2_hevc_dpb_entry *e;
	struct mtk_vcodec_mem *mv;
	struct vb2_queue *vq;
	struct vb2_buffer *vb;
	dma_addr_t y, c;

	if (idx >= dp->num_active_dpb_entries)
		return -EINVAL;
	e = &dp->dpb[idx];

	vq = v4l2_m2m_get_vq(inst->ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	vb = vb2_find_buffer(vq, e->timestamp);
	if (!vb)
		return -ENOENT;
	if (vb->index >= MT6765_HEVC_MAX_CAP_BUFS)
		return -EINVAL;

	mv = vdec_hevc_mt6765_mv_buf(inst, vb->index);
	if (!mv)
		return -ENOMEM;

	y = vb2_dma_contig_plane_dma_addr(vb, 0);
	c = vb->num_planes > 1 ? vb2_dma_contig_plane_dma_addr(vb, 1) : y;
	if (c == y)
		c = y + inst->chroma_offset;
	else if (c - y != inst->chroma_offset)
		dev_warn_once(inst->hw.dev,
			      "reference chroma offset differs from the current picture\n");

	ref->y = lower_32_bits(y);
	ref->c = lower_32_bits(c);
	ref->mv = lower_32_bits(mv->dma_addr);
	ref->id = vb->index + 1;
	ref->poc = e->pic_order_cnt_val;
	ref->long_term = e->flags & V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE;

	return 0;
}

static u32 vdec_hevc_mt6765_poc_diff(s32 cur, s32 ref)
{
	return (u32)clamp(cur - ref, -128, 127) & 0xff;
}

/*
 * Reference picture lists before ref_pic_lists_modification(): RefPicListTemp0
 * and RefPicListTemp1 (H.265 8.3.4), repeated cyclically over 16 entries.
 * The hardware applies list_entry_lX itself.
 */
static int vdec_hevc_mt6765_set_lists(struct vdec_hevc_mt6765_inst *inst,
				      const struct v4l2_ctrl_hevc_decode_params *dp,
				      const struct mt6765_hevc_shdr *sh,
				      const struct mt6765_hevc_ref *cur,
				      size_t bs_len)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	const struct v4l2_hevc_dpb_entry *e;
	struct mt6765_hevc_ref refs[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
	struct mt6765_hevc_ref *l0[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
	struct mt6765_hevc_ref *l1[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
	u8 lt_ids[MT6765_HEVC_LIST_LEN] = {};
	const struct mt6765_hevc_ref *r0, *r1;
	unsigned int nb = dp->num_poc_st_curr_before;
	unsigned int na = dp->num_poc_st_curr_after;
	unsigned int nl = dp->num_poc_lt_curr;
	unsigned int n = nb + na + nl, i, k, nearest = 0;
	u32 lt_flags = 0, no_backward = 0, best = U32_MAX;
	int ret;

	if (nb > V4L2_HEVC_DPB_ENTRIES_NUM_MAX || na > V4L2_HEVC_DPB_ENTRIES_NUM_MAX ||
	    nl > V4L2_HEVC_DPB_ENTRIES_NUM_MAX || n > V4L2_HEVC_DPB_ENTRIES_NUM_MAX)
		return -EINVAL;
	if (sh->slice_type == HEVC_SLICE_I)
		n = 0;

	for (i = 0; i < n; i++) {
		u8 idx = i < nb ? dp->poc_st_curr_before[i] :
			 i < nb + na ? dp->poc_st_curr_after[i - nb] :
			 dp->poc_lt_curr[i - nb - na];

		ret = vdec_hevc_mt6765_get_ref(inst, dp, idx, &refs[i]);
		if (ret)
			return ret;
		refs[i].long_term = i >= nb + na;
	}
	for (i = 0; i < n; i++) {
		/* L0: before, after, long-term; L1: after, before, long-term */
		l0[i] = &refs[i];
		l1[i] = i < na ? &refs[nb + i] : i < nb + na ? &refs[i - na] : &refs[i];
	}

	/* Default every entry to the current picture. */
	for (i = 0; i < MT6765_HEVC_LIST_LEN; i++) {
		writel(cur->y, hw->mc + MC_HEVC_L0_Y(i));
		writel(cur->y, hw->mc + MC_HEVC_L1_Y(i));
		writel(cur->c, hw->mc + MC_HEVC_L0_C(i));
		writel(cur->c, hw->mc + MC_HEVC_L1_C(i));
		writel(cur->mv >> 4, hw->amv + HMV_L0_MV(i));
		writel(cur->mv >> 4, hw->amv + HMV_L1_MV(i));
	}

	writel(0, hw->mc + MC_UFO_CTRL);
	writel(HEVLD_ERR_MASK_DEFAULT, hw->hevc + HEVLD_ERR_MASK);
	writel(bs_len, hw->hevc + HEVLD_BS_SIZE);
	writel(HEVLD_EC_CTRL_DEFAULT, hw->hevc + HEVLD_EC_CTRL);
	writel(PP_CTRL40_DEFAULT, hw->pp + PP_CTRL40);

	/* Closest reference in output order, for concealment. */
	for (i = 0; i < n; i++) {
		u32 d = abs(cur->poc - l0[i]->poc);

		if (d < best) {
			best = d;
			nearest = i;
		}
	}
	writel(nearest << 4, hw->amv + HMV_NEAREST_L0);

	/* No entry of either list follows the current picture in output order. */
	if (n) {
		no_backward = 1;
		for (i = 0; i < sh->num_ref_idx[0]; i++)
			if (l0[i % n]->poc > cur->poc)
				no_backward = 0;
		for (i = 0; i < sh->num_ref_idx[1]; i++)
			if (l1[i % n]->poc > cur->poc)
				no_backward = 0;
	}
	writel(no_backward, hw->amv + HMV_NO_BACKWARD_PRED);

	for (i = 0; n && i < MT6765_HEVC_LIST_LEN; i++) {
		if (l0[i % n]->long_term)
			lt_flags |= BIT(i);
		if (l1[i % n]->long_term)
			lt_flags |= BIT(16 + i);
	}
	writel(lt_flags, hw->amv + HMV_LT_FLAGS);

	/* Every long-term picture of the RPS, by picture id. */
	for (i = 0, k = 0; i < dp->num_active_dpb_entries && k < MT6765_HEVC_LIST_LEN; i++) {
		struct mt6765_hevc_ref lt;

		e = &dp->dpb[i];
		if (!(e->flags & V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE))
			continue;
		if (vdec_hevc_mt6765_get_ref(inst, dp, i, &lt))
			continue;
		lt_ids[k++] = lt.id;
	}
	for (i = 0; i < MT6765_HEVC_LIST_LEN / 4; i++)
		writel(lt_ids[4 * i] | lt_ids[4 * i + 1] << 8 |
		       lt_ids[4 * i + 2] << 16 | lt_ids[4 * i + 3] << 24,
		       hw->amv + HMV_LT_IDS(i));

	for (i = 0; i < MT6765_HEVC_LIST_LEN; i++) {
		u32 info0 = 0, info1 = 0;

		if (n) {
			r0 = l0[i % n];
			r1 = l1[i % n];
			info0 = HMV_INFO(r0->id, vdec_hevc_mt6765_poc_diff(cur->poc, r0->poc));
			info1 = HMV_INFO(r1->id, vdec_hevc_mt6765_poc_diff(cur->poc, r1->poc));
		}
		writel(info0, hw->amv + HMV_L0_INFO(i));
		writel(info1, hw->amv + HMV_L1_INFO(i));
	}

	writel(cur->mv >> 4, hw->amv + HMV_CUR_MV);
	writel(1, hw->mc + MC_CTRLB5C);

	for (i = 0; n && i < MT6765_HEVC_LIST_LEN; i++) {
		r0 = l0[i % n];
		r1 = l1[i % n];
		writel(r0->mv >> 4, hw->amv + HMV_L0_MV(i));
		writel(r0->y, hw->mc + MC_HEVC_L0_Y(i));
		writel(r0->c, hw->mc + MC_HEVC_L0_C(i));
		writel(r1->mv >> 4, hw->amv + HMV_L1_MV(i));
		writel(r1->y, hw->mc + MC_HEVC_L1_Y(i));
		writel(r1->c, hw->mc + MC_HEVC_L1_C(i));
	}

	return 0;
}

static void vdec_hevc_mt6765_set_output(struct vdec_hevc_mt6765_inst *inst,
					const struct v4l2_ctrl_hevc_sps *sps,
					const struct mt6765_hevc_ref *cur)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	u32 w16 = (inst->width_ctbs << inst->log2_ctb) >> 4;
	u32 h16 = (inst->height_ctbs << inst->log2_ctb) >> 4;

	mt6765_setbits(hw->mc + MC_CTRLAF8, BIT(8));
	writel(sps->pic_width_in_luma_samples, hw->mc + MC_PIC_W);
	writel(sps->pic_height_in_luma_samples, hw->mc + MC_PIC_H);
	writel(inst->ctx->picinfo.buf_w >> 4, hw->mc + MC_PITCH_MB2);
	writel(inst->chroma_offset, hw->mc + MC_CUR_C_OFFSET);

	/* Output: luma in 512-byte units, chroma in 256-byte units. */
	writel(1, hw->mc + MC_OUT_EN);
	writel(cur->y >> 9, hw->mc + MC_OUT_Y);
	writel(cur->c >> 8, hw->mc + MC_OUT_C);
	writel(w16, hw->mc + MC_OUT_PITCH_MB);
	writel(sps->chroma_format_idc ? 3 : 2, hw->mc + MC_CTRL238);
	writel(1, hw->mc + MC_CTRL250);
	writel(w16 - 1, hw->mc + MC_OUT_MB_W_M1);
	writel(h16 - 1, hw->mc + MC_OUT_MB_H_M1);

	/* 8-bit output */
	writel(0, hw->mc + MC_HIGH_BIT_DEPTH);
	writel(0, hw->pp + PP_HIGH_BIT_DEPTH0);
	writel(0, hw->pp + PP_HIGH_BIT_DEPTH1);
}

/* Post-processing SRAM partition, needed above 2048x1088. */
static int vdec_hevc_mt6765_set_sram(struct vdec_hevc_mt6765_inst *inst,
				     const struct v4l2_ctrl_hevc_sps *sps)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	u32 w = ALIGN(sps->pic_width_in_luma_samples, 64);
	u32 h = ALIGN(sps->pic_height_in_luma_samples, 32);
	u32 a, b, c, total;

	if (sps->pic_width_in_luma_samples <= 2048 &&
	    sps->pic_height_in_luma_samples <= 1088)
		return 0;

	a = (w >> 5) + (h >> 4);
	b = a + (h >> 5);
	total = (h >> 4) + 2 * (h >> 3) + (w >> 1) + (h >> 2) + (w >> 3) + b;
	if (total > PP_SRAM_UNITS)
		return -EOPNOTSUPP;

	c = (h >> 2) + (w >> 1);
	writel(0, hw->pp + PP_SRAM_OFF(0));
	writel(w >> 2, hw->pp + PP_SRAM_OFF(1));
	writel(w >> 1, hw->pp + PP_SRAM_OFF(2));
	writel(c, hw->pp + PP_SRAM_OFF(3));
	writel(c + (h >> 3), hw->pp + PP_SRAM_OFF(4));
	writel(c + (h >> 3) + (h >> 4), hw->pp + PP_SRAM_OFF(5));
	writel(c + (h >> 3) + (h >> 4) + (w >> 4), hw->pp + PP_SRAM_OFF(6));
	writel(w >> 1, hw->pp + PP_SRAM_OFF(7));
	writel(w >> 5, hw->pp + PP_SRAM_OFF2(0));
	writel(a, hw->pp + PP_SRAM_OFF2(1));
	writel(b, hw->pp + PP_SRAM_OFF2(2));
	writel((b + (h >> 3)) << 16, hw->pp + PP_SRAM_TOTAL);

	return 0;
}

static void vdec_hevc_mt6765_set_shdr(struct vdec_hevc_mt6765_inst *inst,
				      const struct v4l2_ctrl_hevc_sps *sps,
				      const struct v4l2_ctrl_hevc_pps *pps,
				      const struct v4l2_ctrl_hevc_decode_params *dp,
				      const struct mt6765_hevc_shdr *sh, u32 nal_type)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	bool sao = sps->flags & V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET;
	u32 n = sh->slice_type == HEVC_SLICE_I ? 0 : vdec_hevc_mt6765_num_pic_total(dp);
	u32 val;

	val = (sao && sh->sao_luma) << 5 |
	      (sao && sh->sao_chroma) << 6 |
	      sh->cabac_init << 7 |
	      (sh->qp_y & 0x7f) << 8 |
	      ((sh->cb_qp_offset + pps->pps_cb_qp_offset) & 0x1f) << 16 |
	      ((sh->cr_qp_offset + pps->pps_cr_qp_offset) & 0x1f) << 24;
	writel(val, hw->hevc + HEVLD_SHDR1);

	val = ((sh->num_ref_idx[0] - 1) & 0xf) |
	      ((sh->num_ref_idx[1] - 1) & 0xf) << 4 |
	      (sh->collocated_ref_idx & 0xf) << 8 |
	      (sh->max_num_merge_cand & 0x7) << 12 |
	      (sh->beta_offset_div2 & 0x1f) << 16 |
	      (sh->tc_offset_div2 & 0x1f) << 21 |
	      sh->temporal_mvp << 26 |
	      sh->collocated_from_l0 << 27 |
	      sh->mvd_l1_zero << 28 |
	      sh->lf_across_slices << 29 |
	      sh->deblocking_disabled << 30;
	writel(val, hw->hevc + HEVLD_SHDR2);

	val = (sh->ref_rps_num_delta_pocs & 0x1f) |
	      (sh->rps_num_delta_pocs & 0x3f) << 8 |
	      ((sh->num_long_term_sps + sh->num_long_term_pics) & 0x1f) << 16 |
	      (sh->num_long_term_sps & 0x1f) << 24;
	writel(val, hw->hevc + HEVLD_SHDR_RPS);

	writel(vdec_hevc_mt6765_num_pic_total_reg(n), hw->hevc + HEVLD_NUM_PIC_TOTAL);
	writel((nal_type & 0x3f) << 8 | HEVLD_NAL_CTRL_DEFAULT,
	       hw->hevc + HEVLD_NAL_CTRL);
}

static int vdec_hevc_mt6765_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
				   struct vdec_fb *unused, bool *res_chg)
{
	struct vdec_hevc_mt6765_inst *inst = h_vdec;
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	struct mt6765_vdec_hw *hw = &inst->hw;
	const struct v4l2_ctrl_hevc_decode_params *dp;
	const struct v4l2_ctrl_hevc_sps *sps;
	const struct v4l2_ctrl_hevc_pps *pps;
	const struct v4l2_ctrl_hevc_scaling_matrix *sm;
	struct mtk_video_dec_buf *src, *dst;
	struct mt6765_hevc_shdr sh = {};
	struct mt6765_hevc_ref cur = {};
	struct mtk_vcodec_mem *mv;
	struct vdec_fb *fb;
	u32 nal_type, hw_nal_type, err, lcu, done;
	size_t bs_room, bs_len, mv_size;
	unsigned int index;
	int offset, ret;
	u8 *tail;

	*res_chg = false;

	/* No firmware state to flush. */
	if (!bs)
		return 0;

	fb = ctx->dev->vdec_pdata->get_cap_buffer(ctx);
	if (!fb)
		return -ENOMEM;

	src = container_of(bs, struct mtk_video_dec_buf, bs_buffer);
	dst = container_of(fb, struct mtk_video_dec_buf, frame_buffer);
	v4l2_m2m_buf_copy_metadata(&src->m2m_buf.vb, &dst->m2m_buf.vb, true);

	dp = vdec_hevc_mt6765_ctrl(ctx, V4L2_CID_STATELESS_HEVC_DECODE_PARAMS);
	sps = vdec_hevc_mt6765_ctrl(ctx, V4L2_CID_STATELESS_HEVC_SPS);
	pps = vdec_hevc_mt6765_ctrl(ctx, V4L2_CID_STATELESS_HEVC_PPS);
	sm = vdec_hevc_mt6765_ctrl(ctx, V4L2_CID_STATELESS_HEVC_SCALING_MATRIX);
	if (!dp || !sps || !pps || !sm)
		return -EINVAL;

	ret = vdec_hevc_mt6765_check(inst, sps, pps);
	if (ret) {
		mtk_vdec_err(ctx, "unsupported stream parameters (%d)", ret);
		return ret;
	}

	index = dst->m2m_buf.vb.vb2_buf.index;
	if (index >= MT6765_HEVC_MAX_CAP_BUFS) {
		mtk_vdec_err(ctx, "capture buffer index %u out of range", index);
		return -EINVAL;
	}

	/* MV buffers follow the capture buffers; resize on a new geometry. */
	mv_size = ctx->picinfo.buf_w * ctx->picinfo.buf_h / 4 + 0x200;
	if (inst->mv_buf_size != mv_size) {
		vdec_hevc_mt6765_free_mv(inst);
		inst->mv_buf_size = mv_size;
	}
	mv = vdec_hevc_mt6765_mv_buf(inst, index);
	if (!mv)
		return -ENOMEM;

	/*
	 * The core finds the chroma of every reference at the same offset
	 * from its luma. When both planes are one buffer, imported twice,
	 * the chroma plane starts right after the luma plane.
	 */
	if (fb->base_c.dma_addr == fb->base_y.dma_addr) {
		if (vb2_plane_size(&dst->m2m_buf.vb.vb2_buf, 0) <
		    fb->base_y.size + fb->base_c.size)
			return -EINVAL;
		inst->chroma_offset = fb->base_y.size;
	} else {
		inst->chroma_offset = fb->base_c.dma_addr - fb->base_y.dma_addr;
	}
	if (upper_32_bits(fb->base_y.dma_addr) || upper_32_bits(bs->dma_addr) ||
	    upper_32_bits(mv->dma_addr) || (fb->base_y.dma_addr & 0x1ff) ||
	    (inst->chroma_offset & 0xff) ||
	    inst->chroma_offset < ctx->picinfo.buf_w *
				  ALIGN(sps->pic_height_in_luma_samples, MT6765_HEVC_ALIGN))
		return -EINVAL;

	cur.y = lower_32_bits(fb->base_y.dma_addr);
	cur.c = cur.y + inst->chroma_offset;
	cur.mv = lower_32_bits(mv->dma_addr);
	cur.id = index + 1;
	cur.poc = dp->pic_order_cnt_val;

	/* Terminate the access unit so the core stops at the end of it. */
	bs_room = vb2_plane_size(&src->m2m_buf.vb.vb2_buf, 0);
	bs_len = bs->size + MT6765_HEVC_BS_TAIL_LEN;
	if (bs_len + MT6765_HEVC_BS_PADDING > bs_room) {
		mtk_vdec_err(ctx, "bitstream buffer needs %u bytes of padding",
			     MT6765_HEVC_BS_TAIL_LEN + MT6765_HEVC_BS_PADDING);
		return -EINVAL;
	}
	tail = (u8 *)bs->va + bs->size;
	tail[0] = 0;
	tail[1] = 0;
	tail[2] = 0;
	tail[3] = 1;
	tail[4] = 0xff;

	offset = vdec_hevc_mt6765_find_slice(bs->va, bs->size, &nal_type);
	if (offset < 0) {
		mtk_vdec_err(ctx, "pic %u: no slice segment in the access unit",
			     inst->num_pics);
		return offset;
	}

	ret = mt6765_vdec_select(hw);
	if (ret)
		return ret;
	vdec_hevc_mt6765_reset(hw);

	ret = vdec_hevc_mt6765_vld_init(hw, bs->dma_addr, bs_len, offset);
	if (ret)
		goto err_reset;

	ret = vdec_hevc_mt6765_seek_slice(hw, &hw_nal_type);
	if (ret)
		goto err_reset;
	if (hw_nal_type != nal_type)
		dev_warn(hw->dev, "NAL type mismatch: stream %u, shifter %u\n",
			 nal_type, hw_nal_type);

	/* The header parsers below depend on the parameter sets. */
	vdec_hevc_mt6765_set_sps_pps(inst, sps, pps);
	ret = vdec_hevc_mt6765_set_tiles(inst, pps);
	if (ret)
		goto err_reset;

	ret = vdec_hevc_mt6765_parse_shdr(inst, sps, pps, dp, nal_type, &sh);
	if (ret)
		goto err_reset;

	ret = vdec_hevc_mt6765_set_lists(inst, dp, &sh, &cur, bs_len);
	if (ret)
		goto err_reset;
	vdec_hevc_mt6765_set_output(inst, sps, &cur);
	vdec_hevc_mt6765_set_scaling(inst, sps, sm);
	vdec_hevc_mt6765_set_shdr(inst, sps, pps, dp, &sh, nal_type);
	ret = vdec_hevc_mt6765_set_sram(inst, sps);
	if (ret)
		goto err_reset;

	/* Output write guard over the current picture, as for H.264. */
	writel((cur.c + inst->chroma_offset / 2) >> 4, hw->mc + MC_OUT_END);
	writel(cur.y >> 4, hw->mc + MC_OUT_START);
	writel(1, hw->mc + MC_OUT_GUARD_EN);
	/* Write-range guards: left fully open until their units are confirmed. */
	writel(0, hw->misc + MISC_PP_GUARD_START);
	writel(0xffffffff, hw->misc + MISC_PP_GUARD_END);
	writel(0, hw->misc + MISC_MV_GUARD_START);
	writel(0xffffffff, hw->misc + MISC_MV_GUARD_END);

	readl(hw->hevc + HEVLD_BS_PEEK);
	writel(1, hw->hevc + HEVLD_DEC_START);

	ret = mtk_vcodec_wait_for_done_ctx(ctx, MTK_INST_IRQ_RECEIVED,
					   WAIT_INTR_TIMEOUT_MS, MTK_VDEC_CORE);
	if (ret) {
		mt6765_vdec_break(hw);
		goto err_reset;
	}

	err = readl(hw->hevc + HEVLD_ERR_MASK) &
	      (readl(hw->hevc + HEVLD_ERR_STATUS0) | readl(hw->hevc + HEVLD_ERR_STATUS1));
	lcu = readl(hw->hevc + HEVLD_LCU_POS);
	done = readl(hw->hevc + HEVLD_PIC_DONE) & HEVLD_PIC_DONE_BIT;
	if (err || (lcu & 0xffff) != inst->width_ctbs - 1 ||
	    (lcu >> 16) != inst->height_ctbs - 1) {
		mtk_vdec_err(ctx, "pic %u: error %#x, stopped at CTB (%u,%u) of %ux%u%s",
			     inst->num_pics, err, lcu & 0xffff, lcu >> 16,
			     inst->width_ctbs, inst->height_ctbs,
			     done ? "" : ", not complete");
		ret = -EIO;
	}

	inst->num_pics++;
	return ret;

err_reset:
	writel(0x101, hw->vld + VLD_SRST);
	writel(0, hw->vld + VLD_SRST);
	mtk_vdec_err(ctx, "pic %u: decode failed (%d)", inst->num_pics, ret);
	return ret;
}

static void vdec_hevc_mt6765_get_pic_info(struct vdec_hevc_mt6765_inst *inst,
					  struct vdec_pic_info *pic)
{
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;

	/*
	 * MTK block mode (16x32 luma tiles, 16x16 interleaved chroma tiles),
	 * padded to the largest CTB so whole CTBs can be written.
	 */
	ctx->picinfo.buf_w = ALIGN(ctx->picinfo.pic_w, MT6765_HEVC_ALIGN);
	ctx->picinfo.buf_h = ALIGN(ctx->picinfo.pic_h, MT6765_HEVC_ALIGN);
	ctx->picinfo.fb_sz[0] = ctx->picinfo.buf_w * ctx->picinfo.buf_h;
	ctx->picinfo.fb_sz[1] = ctx->picinfo.fb_sz[0] / 2;

	*pic = ctx->picinfo;
}

static int vdec_hevc_mt6765_get_param(void *h_vdec, enum vdec_get_param_type type,
				      void *out)
{
	struct vdec_hevc_mt6765_inst *inst = h_vdec;
	struct v4l2_rect *cr;

	switch (type) {
	case GET_PARAM_PIC_INFO:
		vdec_hevc_mt6765_get_pic_info(inst, out);
		break;
	case GET_PARAM_DPB_SIZE:
		*(unsigned int *)out = V4L2_HEVC_DPB_ENTRIES_NUM_MAX + 1;
		break;
	case GET_PARAM_CROP_INFO:
		cr = out;
		cr->left = 0;
		cr->top = 0;
		cr->width = inst->ctx->picinfo.pic_w;
		cr->height = inst->ctx->picinfo.pic_h;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

const struct vdec_common_if vdec_hevc_slice_mt6765_if = {
	.init		= vdec_hevc_mt6765_init,
	.decode		= vdec_hevc_mt6765_decode,
	.get_param	= vdec_hevc_mt6765_get_param,
	.deinit		= vdec_hevc_mt6765_deinit,
};
