// SPDX-License-Identifier: GPL-2.0
/*
 * H.264 stateless decoding on MT6765.
 *
 * MT6765 has no video co-processor, so this backend programs the decoder
 * core directly. Userspace supplies SPS, PPS, scaling matrix and decode
 * parameters (frame based, Annex-B). The first slice header of each picture
 * is walked with the hardware barrel shifter; the hardware itself parses
 * ref_pic_list_modification(), pred_weight_table() and the headers of the
 * remaining slices, and decodes the whole picture in one run.
 *
 * Frame, MBAFF and field (PAFF) pictures are supported; the two fields of a
 * frame are decoded into the same capture buffer, one request each. FMO/ASO
 * and anything other than 8-bit 4:2:0 are not supported by the core.
 */

#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <media/v4l2-h264.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "../mtk_vcodec_dec.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../vdec_drv_base.h"
#include "../vdec_drv_if.h"
#include "vdec_h264_req_common.h"
#include "vdec_mt6765_hw.h"

#define MT6765_H264_MAX_LIST_REFS	32
#define MT6765_H264_MAX_CAP_BUFS	32

enum mt6765_h264_slice_type {
	SLICE_P = 0,
	SLICE_B = 1,
	SLICE_I = 2,
	SLICE_SP = 3,
	SLICE_SI = 4,
};

/* Fields of the first slice header that the driver has to provide. */
struct mt6765_h264_shdr {
	u32 first_mb_in_slice;
	u32 slice_type;		/* 0..4 */
	u32 raw_slice_type;	/* 0..9 as coded */
	u32 frame_num;
	bool field_pic;
	bool bottom_field;
	bool direct_spatial_mv_pred;
	u32 num_ref_idx_l0_active_minus1;
	u32 num_ref_idx_l1_active_minus1;
	u32 cabac_init_idc;
	s32 slice_qp_delta;
	u32 disable_deblocking_filter_idc;
	s32 slice_alpha_c0_offset_div2;
	s32 slice_beta_offset_div2;
};

struct vdec_h264_mt6765_inst {
	struct mtk_vcodec_dec_ctx *ctx;
	struct mt6765_vdec_hw hw;

	struct mtk_vcodec_mem rowbuf_a;
	struct mtk_vcodec_mem rowbuf_b;
	struct mtk_vcodec_mem vld_workbuf;

	/* Co-located MV buffers, one per capture buffer index. */
	struct mtk_vcodec_mem mv_buf[MT6765_H264_MAX_CAP_BUFS];
	size_t mv_buf_size;

	struct v4l2_h264_dpb_entry dpb[V4L2_H264_NUM_DPB_ENTRIES];

	/* Distance from luma to chroma, identical for every capture buffer. */
	u32 chroma_offset;

	unsigned int width_mbs;
	unsigned int height_mbs;
	bool direct_8x8;
	unsigned int num_pics;
};

struct mt6765_h264_ref {
	dma_addr_t y;
	dma_addr_t mv;
	u32 slot;
	u32 pic_num;	/* PicNum or LongTermPicNum, as the current picture sees it */
	s32 top_poc;
	s32 bottom_poc;
	u8 fields;	/* V4L2_H264_{TOP,BOTTOM}_FIELD_REF or V4L2_H264_FRAME_REF */
	bool long_term;
};

static int vdec_h264_mt6765_alloc(struct vdec_h264_mt6765_inst *inst,
				  struct mtk_vcodec_mem *mem, size_t size)
{
	if (mem->va && mem->size >= size)
		return 0;
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);

	mem->size = size;
	return mtk_vcodec_mem_alloc(inst->ctx, mem);
}

static void vdec_h264_mt6765_free_mv(struct vdec_h264_mt6765_inst *inst)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(inst->mv_buf); i++)
		if (inst->mv_buf[i].va)
			mtk_vcodec_mem_free(inst->ctx, &inst->mv_buf[i]);
	inst->mv_buf_size = 0;
}

static struct mtk_vcodec_mem *
vdec_h264_mt6765_mv_buf(struct vdec_h264_mt6765_inst *inst, unsigned int index)
{
	struct mtk_vcodec_mem *mem;

	if (index >= ARRAY_SIZE(inst->mv_buf))
		return NULL;

	mem = &inst->mv_buf[index];
	if (vdec_h264_mt6765_alloc(inst, mem, inst->mv_buf_size))
		return NULL;

	return mem;
}

static int vdec_h264_mt6765_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_h264_mt6765_inst *inst;
	int ret;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	mt6765_vdec_hw_get(&inst->hw, ctx);

	ret = vdec_h264_mt6765_alloc(inst, &inst->rowbuf_a, MT6765_VDEC_ROWBUF_A_SZ);
	if (ret)
		goto err;
	ret = vdec_h264_mt6765_alloc(inst, &inst->rowbuf_b, MT6765_VDEC_ROWBUF_B_SZ);
	if (ret)
		goto err;
	ret = vdec_h264_mt6765_alloc(inst, &inst->vld_workbuf,
				     MT6765_VDEC_VLD_WORKBUF_SZ);
	if (ret)
		goto err;

	ctx->drv_handle = inst;
	return 0;

err:
	if (inst->vld_workbuf.va)
		mtk_vcodec_mem_free(ctx, &inst->vld_workbuf);
	if (inst->rowbuf_b.va)
		mtk_vcodec_mem_free(ctx, &inst->rowbuf_b);
	if (inst->rowbuf_a.va)
		mtk_vcodec_mem_free(ctx, &inst->rowbuf_a);
	kfree(inst);
	return ret;
}

static void vdec_h264_mt6765_deinit(void *h_vdec)
{
	struct vdec_h264_mt6765_inst *inst = h_vdec;

	vdec_h264_mt6765_free_mv(inst);
	mtk_vcodec_mem_free(inst->ctx, &inst->vld_workbuf);
	mtk_vcodec_mem_free(inst->ctx, &inst->rowbuf_b);
	mtk_vcodec_mem_free(inst->ctx, &inst->rowbuf_a);
	kfree(inst);
}

/* Return the offset of the 00 00 01 prefix of the first VCL NAL unit. */
static int vdec_h264_mt6765_find_slice(const u8 *data, size_t size)
{
	size_t i;

	for (i = 0; i + 3 < size; i++) {
		u8 type;

		if (data[i] || data[i + 1] || data[i + 2] != 1)
			continue;

		type = data[i + 3] & 0x1f;
		if (type == NAL_NON_IDR_SLICE || type == NAL_IDR_SLICE)
			return i;
		i += 2;
	}

	return -ENOENT;
}

/*
 * Walk the slice header up to and including num_ref_idx_active_override,
 * with the hardware ue/se/bit readers.
 */
static int vdec_h264_mt6765_parse_shdr_head(struct vdec_h264_mt6765_inst *inst,
					    const struct v4l2_ctrl_h264_sps *sps,
					    const struct v4l2_ctrl_h264_pps *pps,
					    const struct v4l2_ctrl_h264_decode_params *dp,
					    struct mt6765_h264_shdr *sh)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	bool idr = dp->flags & V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC;
	u32 word;

	word = readl(hw->avld + AVLD_BS_PEEK);
	if ((word & 0xffffff00) != 0x00000100) {
		dev_err(hw->dev, "shifter not at a start code (%08x)\n", word);
		return -EINVAL;
	}
	/* start code prefix and NAL header */
	mt6765_vdec_skip(hw, 32);

	sh->first_mb_in_slice = mt6765_vdec_ue(hw);
	sh->raw_slice_type = mt6765_vdec_ue(hw);
	sh->slice_type = sh->raw_slice_type % 5;
	mt6765_vdec_ue(hw);	/* pic_parameter_set_id */

	if (sps->flags & V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE)
		return -EOPNOTSUPP;

	sh->frame_num = mt6765_vdec_bits(hw, sps->log2_max_frame_num_minus4 + 4);

	if (!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY)) {
		sh->field_pic = mt6765_vdec_bits(hw, 1);
		if (sh->field_pic)
			sh->bottom_field = mt6765_vdec_bits(hw, 1);
	}
	if (idr)
		mt6765_vdec_ue(hw);	/* idr_pic_id */

	if (sps->pic_order_cnt_type == 0) {
		mt6765_vdec_bits(hw, sps->log2_max_pic_order_cnt_lsb_minus4 + 4);
		if ((pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT) &&
		    !sh->field_pic)
			mt6765_vdec_se(hw);
	} else if (sps->pic_order_cnt_type == 1 &&
		   !(sps->flags & V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO)) {
		mt6765_vdec_se(hw);
		if ((pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT) &&
		    !sh->field_pic)
			mt6765_vdec_se(hw);
	}

	if (pps->flags & V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT)
		mt6765_vdec_ue(hw);

	if (sh->slice_type == SLICE_B)
		sh->direct_spatial_mv_pred = mt6765_vdec_bits(hw, 1);

	sh->num_ref_idx_l0_active_minus1 = pps->num_ref_idx_l0_default_active_minus1;
	sh->num_ref_idx_l1_active_minus1 = pps->num_ref_idx_l1_default_active_minus1;
	if (sh->slice_type == SLICE_P || sh->slice_type == SLICE_SP ||
	    sh->slice_type == SLICE_B) {
		if (mt6765_vdec_bits(hw, 1)) {
			sh->num_ref_idx_l0_active_minus1 = mt6765_vdec_ue(hw);
			if (sh->slice_type == SLICE_B)
				sh->num_ref_idx_l1_active_minus1 = mt6765_vdec_ue(hw);
		}
	}

	if (sh->frame_num != dp->frame_num)
		dev_warn(hw->dev, "frame_num mismatch: stream %u, params %u\n",
			 sh->frame_num, dp->frame_num);
	if (sh->field_pic != !!(dp->flags & V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC) ||
	    (sh->field_pic &&
	     sh->bottom_field != !!(dp->flags & V4L2_H264_DECODE_PARAM_FLAG_BOTTOM_FIELD))) {
		dev_err(hw->dev, "picture structure differs from the decode parameters\n");
		return -EINVAL;
	}

	return 0;
}

/* Remainder of the slice header, after the lists have been programmed. */
static int vdec_h264_mt6765_parse_shdr_tail(struct vdec_h264_mt6765_inst *inst,
					    const struct v4l2_ctrl_h264_pps *pps,
					    const struct v4l2_ctrl_h264_decode_params *dp,
					    struct mt6765_h264_shdr *sh)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	int ret;

	if (sh->slice_type != SLICE_I && sh->slice_type != SLICE_SI) {
		/* The hardware parses ref_pic_list_modification() itself. */
		writel(1, hw->avld + AVLD_REORDER);
		ret = mt6765_vdec_poll_set(hw, hw->avld + AVLD_REORDER);
		if (ret)
			return ret;
	}

	if (((pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED) &&
	     (sh->slice_type == SLICE_P || sh->slice_type == SLICE_SP)) ||
	    (pps->weighted_bipred_idc == 1 && sh->slice_type == SLICE_B)) {
		/* ... and pred_weight_table(). */
		mt6765_setbits(hw->misc + MISC_CTRLF0, BIT(0));
		writel(1, hw->avld + AVLD_PRED_WEIGHT);
		ret = mt6765_vdec_poll_set(hw, hw->avld + AVLD_PRED_WEIGHT);
		mt6765_clrbits(hw->misc + MISC_CTRLF0, BIT(0));
		if (ret)
			return ret;
	}

	if (dp->nal_ref_idc)
		mt6765_vdec_skip(hw, dp->dec_ref_pic_marking_bit_size);

	if ((pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE) &&
	    sh->slice_type != SLICE_I && sh->slice_type != SLICE_SI)
		sh->cabac_init_idc = mt6765_vdec_ue(hw);

	sh->slice_qp_delta = mt6765_vdec_se(hw);

	if (sh->slice_type == SLICE_SP || sh->slice_type == SLICE_SI) {
		if (sh->slice_type == SLICE_SP)
			mt6765_vdec_bits(hw, 1);	/* sp_for_switch_flag */
		mt6765_vdec_se(hw);			/* slice_qs_delta */
	}

	if (pps->flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT) {
		sh->disable_deblocking_filter_idc = mt6765_vdec_ue(hw);
		if (sh->disable_deblocking_filter_idc != 1) {
			sh->slice_alpha_c0_offset_div2 = mt6765_vdec_se(hw);
			sh->slice_beta_offset_div2 = mt6765_vdec_se(hw);
		}
	}

	if (pps->num_slice_groups_minus1)
		return -EOPNOTSUPP;

	return 0;
}

static void vdec_h264_mt6765_set_sps_pps(struct vdec_h264_mt6765_inst *inst,
					 const struct v4l2_ctrl_h264_sps *sps,
					 const struct v4l2_ctrl_h264_pps *pps,
					 const struct v4l2_ctrl_h264_scaling_matrix *sm)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	/* V4L2 sets this flag whenever the scaling matrix control applies. */
	bool scaling = pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT;
	u32 val;
	int i;

	if (scaling) {
		for (i = 0; i < 6; i++)
			mt6765_vdec_write_scaling_list(hw, i, sm->scaling_list_4x4[i]);
		/* Only the luma 8x8 lists exist for 4:2:0. */
		mt6765_vdec_write_scaling_list(hw, 6, sm->scaling_list_8x8[0]);
		mt6765_vdec_write_scaling_list(hw, 7, sm->scaling_list_8x8[1]);
	}

	val = (sps->chroma_format_idc & 0x3) |
	      (sps->log2_max_frame_num_minus4 & 0xf) << 2 |
	      (sps->pic_order_cnt_type & 0x3) << 6 |
	      (sps->log2_max_pic_order_cnt_lsb_minus4 & 0xf) << 8 |
	      !!(sps->flags & V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO) << 12 |
	      (sps->max_num_ref_frames & 0x1f) << 13 |
	      !!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) << 18 |
	      !!(sps->flags & V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD) << 19 |
	      !!(sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE) << 20 |
	      BIT(21);
	writel(val, hw->avld + AVLD_SPS);
	writel(sps->pic_width_in_mbs_minus1 |
	       sps->pic_height_in_map_units_minus1 << 16,
	       hw->top + VLDTOP_PIC_MB_SIZE);
	writel(sps->bit_depth_luma_minus8 | sps->bit_depth_chroma_minus8 << 4,
	       hw->top + VLDTOP_BIT_DEPTH);

	val = !!(pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE) |
	      !!(pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT) << 1 |
	      !!(pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED) << 2 |
	      (pps->weighted_bipred_idc & 0x3) << 3 |
	      (pps->pic_init_qp_minus26 & 0x3f) << 5 |
	      (pps->chroma_qp_index_offset & 0x1f) << 11 |
	      !!(pps->flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT) << 16 |
	      !!(pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED) << 17 |
	      !!(pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE) << 18 |
	      (pps->second_chroma_qp_index_offset & 0x1f) << 19;
	writel(val, hw->avld + AVLD_PPS);

	/* Bits 10..17: per-list scaling flags (all lists are written above). */
	writel((pps->num_ref_idx_l0_default_active_minus1 & 0x1f) |
	       (pps->num_ref_idx_l1_default_active_minus1 & 0x1f) << 5 |
	       (scaling ? 0xff << 10 : 0),
	       hw->avld + AVLD_PPS2);
}

static void vdec_h264_mt6765_set_shdr1(struct vdec_h264_mt6765_inst *inst,
				       const struct mt6765_h264_shdr *sh)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	u32 val;

	val = readl(hw->avld + AVLD_FIRST_MB) & 0xfffe0000;
	writel(val | (sh->first_mb_in_slice & 0x1fff), hw->avld + AVLD_FIRST_MB);

	val = readl(hw->avld + AVLD_SHDR1) & GENMASK(12, 0);
	val |= (sh->raw_slice_type & 0xf) << 13 |
	       sh->field_pic << 17 |
	       sh->bottom_field << 18 |
	       sh->direct_spatial_mv_pred << 19 |
	       (sh->num_ref_idx_l0_active_minus1 & 0x1f) << 20 |
	       (sh->num_ref_idx_l1_active_minus1 & 0x1f) << 25;
	writel(val, hw->avld + AVLD_SHDR1);
}

/*
 * POC word of one field of a reference. Frame references take two words,
 * one per field, and say which field comes first; field references take
 * one word and do not.
 */
static u32 vdec_h264_mt6765_poc_word(const struct mt6765_h264_ref *ref, bool bottom)
{
	u32 val;

	val = (bottom ? ref->bottom_poc : ref->top_poc) & AMV_POC_MASK;
	val |= ref->slot << AMV_POC_SLOT_SHIFT;
	if (bottom)
		val |= AMV_POC_BOTTOM;
	if (ref->long_term)
		val |= AMV_POC_LONG_TERM;
	if (ref->fields == V4L2_H264_FRAME_REF && ref->top_poc <= ref->bottom_poc)
		val |= AMV_POC_TOP_FIRST;

	return val;
}

static int vdec_h264_mt6765_get_ref(struct vdec_h264_mt6765_inst *inst,
				    const struct v4l2_ctrl_h264_decode_params *dp,
				    const struct v4l2_h264_reflist_builder *builder,
				    const struct v4l2_h264_reference *r,
				    struct mt6765_h264_ref *ref)
{
	const struct v4l2_h264_dpb_entry *e = &dp->dpb[r->index];
	struct vb2_queue *vq;
	struct vb2_buffer *vb;
	struct mtk_vcodec_mem *mv;
	dma_addr_t c;
	int num;

	vq = v4l2_m2m_get_vq(inst->ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	vb = vb2_find_buffer(vq, e->reference_ts);
	if (!vb)
		return -ENOENT;

	mv = vdec_h264_mt6765_mv_buf(inst, vb->index);
	if (!mv)
		return -ENOMEM;

	ref->y = vb2_dma_contig_plane_dma_addr(vb, 0);
	c = vb->num_planes > 1 ? vb2_dma_contig_plane_dma_addr(vb, 1) :
				 ref->y + inst->chroma_offset;
	if (c != ref->y && c - ref->y != inst->chroma_offset)
		dev_warn_once(inst->hw.dev,
			      "reference chroma offset differs from the current picture\n");

	ref->mv = mv->dma_addr;
	ref->slot = vb->index;
	ref->top_poc = e->top_field_order_cnt;
	ref->bottom_poc = e->bottom_field_order_cnt;
	ref->fields = r->fields;
	ref->long_term = builder->refs[r->index].longterm;

	/*
	 * FrameNumWrap or LongTermFrameIdx (8.2.4.1). Fields count twice,
	 * plus one for the parity of the current field.
	 */
	num = builder->refs[r->index].frame_num;
	if (builder->cur_pic_fields != V4L2_H264_FRAME_REF)
		num = 2 * num + (r->fields == builder->cur_pic_fields);
	ref->pic_num = num;

	return 0;
}

/* Program list entry @i of one of the three lists. */
static void vdec_h264_mt6765_set_entry(struct vdec_h264_mt6765_inst *inst,
				       const struct mt6765_h264_ref *ref,
				       unsigned int i, u32 mc_list,
				       u32 avld_picnum, u32 amv_poc,
				       u32 mc_bottom_mask)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	u32 picnum = (ref->pic_num & GENMASK(18, 0)) |
		     (ref->long_term ? AVLD_PICNUM_LONG_TERM : 0);

	writel(lower_32_bits(ref->y), hw->mc + mc_list + 4 * i);
	writel(picnum, hw->avld + avld_picnum + 4 * i);

	switch (ref->fields) {
	case V4L2_H264_TOP_FIELD_REF:
		writel(vdec_h264_mt6765_poc_word(ref, false), hw->amv + amv_poc + 4 * i);
		break;
	case V4L2_H264_BOTTOM_FIELD_REF:
		writel(vdec_h264_mt6765_poc_word(ref, true), hw->amv + amv_poc + 4 * i);
		mt6765_setbits(hw->mc + mc_bottom_mask, BIT(i));
		break;
	default:
		writel(vdec_h264_mt6765_poc_word(ref, false), hw->amv + amv_poc + 8 * i);
		writel(vdec_h264_mt6765_poc_word(ref, true), hw->amv + amv_poc + 8 * i + 4);
		break;
	}
}

static int vdec_h264_mt6765_set_lists(struct vdec_h264_mt6765_inst *inst,
				      const struct v4l2_ctrl_h264_sps *sps,
				      const struct v4l2_ctrl_h264_decode_params *dp,
				      const struct mt6765_h264_shdr *sh,
				      dma_addr_t cur_y, dma_addr_t cur_mv)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	struct v4l2_h264_reflist_builder builder;
	struct v4l2_h264_reference l0[V4L2_H264_REF_LIST_LEN];
	struct v4l2_h264_reference l1[V4L2_H264_REF_LIST_LEN];
	bool direct_8x8 = sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE;
	u32 max_frame_num = 1 << (sps->log2_max_frame_num_minus4 + 4);
	/* Offset of the bottom half of a co-located MV buffer, 16-byte units */
	u32 col_bottom = direct_8x8 ? 2 : 4;
	struct mt6765_h264_ref ref;
	u32 val;
	int i, n, ret;

	v4l2_h264_init_reflist_builder(&builder, dp, sps, inst->dpb);
	n = min_t(int, builder.num_valid, MT6765_H264_MAX_LIST_REFS);

	/* Default every entry to the current picture. */
	writel(0, hw->mc + MC_P_BOTTOM_MASK);
	writel(1, hw->avld + AVLD_INIT_P_LIST);
	ret = readl_poll_timeout_atomic(hw->avld + AVLD_INIT_P_LIST, val,
					!(val & BIT(0)), 1, 1000);
	if (ret)
		return ret;
	/* PicNum counts fields when decoding a field (8.2.4.1). */
	writel(sh->field_pic ? 2 * max_frame_num : max_frame_num,
	       hw->avld + AVLD_MAX_FRAME_NUM);
	writel(sh->field_pic ? 2 * sh->frame_num + 1 : sh->frame_num,
	       hw->avld + AVLD_CURR_PIC_NUM);
	for (i = 0; i < 32; i++) {
		writel(lower_32_bits(cur_y), hw->mc + MC_P_LIST_Y(i));
		writel(0, hw->amv + AMV_P_POC(i));
		writel(lower_32_bits(cur_y), hw->mc + MC_B0_LIST_Y(i));
		writel(lower_32_bits(cur_y), hw->mc + MC_B1_LIST_Y(i));
		writel(0, hw->amv + AMV_B0_POC(i));
		writel(0, hw->amv + AMV_B1_POC(i));
		writel(lower_32_bits(cur_mv) >> 4, hw->amv + AMV_COL_MV(i));
	}
	writel(0, hw->mc + MC_B0_BOTTOM_MASK);
	writel(0, hw->mc + MC_B1_BOTTOM_MASK);

	inst->direct_8x8 = direct_8x8;
	if (direct_8x8)
		mt6765_setbits(hw->amv + AMV_CTRL220, AMV_CTRL220_DIRECT_8X8);

	if (sh->slice_type == SLICE_P || sh->slice_type == SLICE_SP) {
		v4l2_h264_build_p_ref_list(&builder, l0);
		for (i = 0; i < n; i++) {
			ret = vdec_h264_mt6765_get_ref(inst, dp, &builder, &l0[i], &ref);
			if (ret)
				return ret;
			vdec_h264_mt6765_set_entry(inst, &ref, i, MC_P_LIST_Y(0),
						   AVLD_P_PICNUM(0), AMV_P_POC(0),
						   MC_P_BOTTOM_MASK);
		}
	} else if (sh->slice_type == SLICE_B) {
		v4l2_h264_build_b_ref_lists(&builder, l0, l1);
		for (i = 0; i < n; i++) {
			ret = vdec_h264_mt6765_get_ref(inst, dp, &builder, &l0[i], &ref);
			if (ret)
				return ret;
			vdec_h264_mt6765_set_entry(inst, &ref, i, MC_B0_LIST_Y(0),
						   AVLD_B0_PICNUM(0), AMV_B0_POC(0),
						   MC_B0_BOTTOM_MASK);

			ret = vdec_h264_mt6765_get_ref(inst, dp, &builder, &l1[i], &ref);
			if (ret)
				return ret;
			vdec_h264_mt6765_set_entry(inst, &ref, i, MC_B1_LIST_Y(0),
						   AVLD_B1_PICNUM(0), AMV_B1_POC(0),
						   MC_B1_BOTTOM_MASK);

			/*
			 * Co-located MVs of the L1 entry: one word per field
			 * reference, or top half then bottom half of a frame.
			 */
			val = lower_32_bits(ref.mv) >> 4;
			switch (ref.fields) {
			case V4L2_H264_TOP_FIELD_REF:
				writel(val, hw->amv + AMV_COL_MV(i));
				break;
			case V4L2_H264_BOTTOM_FIELD_REF:
				writel(val + col_bottom, hw->amv + AMV_COL_MV(i));
				break;
			default:
				writel(val, hw->amv + AMV_COL_MV(2 * i));
				writel(val + col_bottom, hw->amv + AMV_COL_MV(2 * i + 1));
				break;
			}
		}
	}

	return 0;
}

static void vdec_h264_mt6765_set_poc(struct vdec_h264_mt6765_inst *inst,
				     const struct v4l2_ctrl_h264_decode_params *dp,
				     const struct mt6765_h264_shdr *sh)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	s32 top = dp->top_field_order_cnt;
	s32 bot = dp->bottom_field_order_cnt;

	/* A field only has its own POC. */
	if (sh->field_pic) {
		writel((sh->bottom_field ? bot : top) & AMV_POC_MASK,
		       hw->amv + AMV_CUR_POC);
		return;
	}

	writel(top & AMV_POC_MASK, hw->amv + AMV_CUR_TOP_POC);
	writel(bot & AMV_POC_MASK, hw->amv + AMV_CUR_BOT_POC);
	writel(min(top, bot) & AMV_POC_MASK, hw->amv + AMV_CUR_POC);
}

static int vdec_h264_mt6765_start(struct vdec_h264_mt6765_inst *inst,
				  const struct v4l2_ctrl_h264_pps *pps,
				  const struct v4l2_ctrl_h264_decode_params *dp,
				  const struct mt6765_h264_shdr *sh,
				  dma_addr_t y, dma_addr_t mv, u32 pitch_mbs)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	u32 w = inst->width_mbs * 16, h = inst->height_mbs * 16;
	/* A field covers every other line of the frame. */
	u32 pic_h_mbs = sh->field_pic ? inst->height_mbs / 2 : inst->height_mbs;
	u32 coff = inst->chroma_offset;
	u32 y32 = lower_32_bits(y);
	u32 cur_mv = lower_32_bits(mv) >> 4;
	u32 val;
	int ret;

	writel(3, hw->misc + MISC_CTRL04);
	writel(4, hw->mc + MC_CTRL90);
	writel(0xffffffff, hw->top + VLDTOP_ERR_MASK1);
	writel(w, hw->mc + MC_PIC_W);
	writel(h, hw->mc + MC_PIC_H);
	writel(0x10, hw->misc + MISC_CTRL04);
	writel(w | h << 16, hw->top + VLDTOP_PIC_PIX_SIZE);
	writel(0xbfdfb0f7, hw->avld + AVLD_ERR_MASK);
	writel(0xbfdfb0f7, hw->avld + AVLD_ERR_MASK2);

	/* Output: luma in 512-byte units, chroma in 256-byte units. */
	writel(1, hw->mc + MC_OUT_EN);
	writel(y32 >> 9, hw->mc + MC_OUT_Y);
	writel((y32 + coff) >> 8, hw->mc + MC_OUT_C);
	writel(1, hw->mc + MC_CTRL250);
	writel(3, hw->mc + MC_CTRL238);
	writel(inst->width_mbs - 1, hw->mc + MC_OUT_MB_W_M1);
	writel(pic_h_mbs - 1, hw->mc + MC_OUT_MB_H_M1);
	writel(pitch_mbs, hw->mc + MC_OUT_PITCH_MB);
	writel((y32 + coff + coff / 2) >> 4, hw->mc + MC_OUT_END);
	writel(y32 >> 4, hw->mc + MC_OUT_START);
	writel(1, hw->mc + MC_OUT_GUARD_EN);
	writel(0x20000, hw->mc + MC_CTRL5E4);
	writel(y32, hw->mc + MC_CUR_Y);
	writel(coff, hw->mc + MC_CHROMA_OFFSET);
	writel(pitch_mbs, hw->mc + MC_PITCH_MB2);

	writel(0xf900a03b, hw->avld + AVLD_MODE2C8);
	/* A bottom field writes the bottom half of the frame's MV buffer. */
	if (sh->field_pic && sh->bottom_field)
		cur_mv += inst->direct_8x8 ? 2 : 4;
	writel(cur_mv, hw->amv + AMV_CUR_MV);

	val = (sh->slice_qp_delta & 0x7f) |
	      (sh->disable_deblocking_filter_idc & 0x3) << 7 |
	      (sh->slice_alpha_c0_offset_div2 & 0xf) << 9 |
	      (sh->slice_beta_offset_div2 & 0xf) << 13 |
	      (dp->nal_ref_idc & 0x3) << 17 |
	      !!(dp->flags & V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC) << 19 |
	      (sh->cabac_init_idc & 0x3) << 20;
	writel(val, hw->avld + AVLD_SHDR2);

	if (pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE) {
		writel(1, hw->avld + AVLD_CABAC_INIT);
		ret = readl_poll_timeout_atomic(hw->avld + AVLD_STATUS25C, val,
						!(val & AVLD_STATUS25C_CABAC_BUSY),
						1, 1000);
		if (ret) {
			dev_err(hw->dev, "CABAC init timeout\n");
			return ret;
		}
	}

	mt6765_setbits(hw->mc + MC_CTRL5E4, 0x1000);
	/*
	 * Interleaved frame output, for frames and fields alike. Stock only
	 * takes the other branch (PP_CTRL3C bit 28 cleared, this bit cleared)
	 * when it hands interlaced output to its deinterlacer.
	 */
	mt6765_setbits(hw->mc + MC_CTRL920, BIT(24));
	writel((readl(hw->mc + MC_CTRL768) & ~0x7) | 4, hw->mc + MC_CTRL768);
	mt6765_setbits(hw->misc + MISC_CTRLF0, BIT(0));
	writel(inst->width_mbs * pic_h_mbs, hw->top + VLDTOP_PIC_TOTAL_MBS);
	writel(0xffffffff, hw->top + VLDTOP_ERR_MASK0);
	writel(lower_32_bits(inst->rowbuf_a.dma_addr), hw->mc + MC_ROWBUF_A);
	writel(lower_32_bits(inst->rowbuf_b.dma_addr), hw->mc + MC_ROWBUF_B);
	writel(0x1201, hw->avld + AVLD_CTRL2D0);
	writel(0x204008, hw->avld + AVLD_CTRL2D4);
	writel((readl(hw->top + VLDTOP_CTRL9C) & 0xffffe000) | 0x400,
	       hw->top + VLDTOP_CTRL9C);
	mt6765_setbits(hw->misc + MISC_CTRL28, BIT(0));

	/* Write-range guards: left fully open until their units are confirmed. */
	writel(0, hw->misc + MISC_PP_GUARD_START);
	writel(0xffffffff, hw->misc + MISC_PP_GUARD_END);
	writel(0, hw->misc + MISC_MV_GUARD_START);
	writel(0xffffffff, hw->misc + MISC_MV_GUARD_END);

	writel(AVLD_CTRL_DEFAULT, hw->avld + AVLD_CTRL);
	writel(1, hw->avld + AVLD_DEC_START);

	return 0;
}

static int vdec_h264_mt6765_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
				   struct vdec_fb *unused, bool *res_chg)
{
	struct vdec_h264_mt6765_inst *inst = h_vdec;
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	struct mt6765_vdec_hw *hw = &inst->hw;
	const struct v4l2_ctrl_h264_decode_params *dp;
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
	const struct v4l2_ctrl_h264_scaling_matrix *sm;
	struct mtk_video_dec_buf *src, *dst;
	struct mt6765_h264_shdr sh = {};
	struct mtk_vcodec_mem *mv;
	struct vdec_fb *fb;
	size_t bs_room;
	u32 err, done;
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

	dp = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_H264_DECODE_PARAMS);
	sps = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_H264_SPS);
	pps = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_H264_PPS);
	sm = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_H264_SCALING_MATRIX);
	if (IS_ERR(dp) || IS_ERR(sps) || IS_ERR(pps) || IS_ERR(sm))
		return -EINVAL;

	if (sps->chroma_format_idc > 1 || sps->bit_depth_luma_minus8 ||
	    sps->bit_depth_chroma_minus8)
		return -EOPNOTSUPP;
	inst->width_mbs = sps->pic_width_in_mbs_minus1 + 1;
	inst->height_mbs = (sps->pic_height_in_map_units_minus1 + 1) *
			   (sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY ? 1 : 2);

	/* MV buffers follow the capture buffers; resize on a new geometry. */
	if (inst->mv_buf_size !=
	    inst->width_mbs * inst->height_mbs * MT6765_VDEC_MV_PER_MB + 0x200) {
		vdec_h264_mt6765_free_mv(inst);
		inst->mv_buf_size = inst->width_mbs * inst->height_mbs *
				    MT6765_VDEC_MV_PER_MB + 0x200;
	}
	mv = vdec_h264_mt6765_mv_buf(inst, dst->m2m_buf.vb.vb2_buf.index);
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
	    (inst->chroma_offset & 0xff))
		return -EINVAL;

	/* Terminate the access unit so the core stops at the end of it. */
	bs_room = vb2_plane_size(&src->m2m_buf.vb.vb2_buf, 0);
	if (bs->size + MT6765_VDEC_BS_PADDING > bs_room) {
		mtk_vdec_err(ctx, "bitstream buffer needs %u bytes of padding",
			     MT6765_VDEC_BS_PADDING);
		return -EINVAL;
	}
	tail = (u8 *)bs->va + bs->size;
	tail[0] = 0;
	tail[1] = 0;
	tail[2] = 0;
	tail[3] = 1;
	tail[4] = 0x09;

	offset = vdec_h264_mt6765_find_slice(bs->va, bs->size);
	if (offset < 0)
		return offset;

	mtk_vdec_h264_update_dpb(dp, inst->dpb);

	ret = mt6765_vdec_select(hw);
	if (ret)
		return ret;
	mt6765_vdec_reset(hw);

	ret = mt6765_vdec_vld_init(hw, bs->dma_addr, bs->size + 5, offset,
				   inst->vld_workbuf.dma_addr);
	if (ret)
		goto err_reset;

	ret = vdec_h264_mt6765_parse_shdr_head(inst, sps, pps, dp, &sh);
	if (ret)
		goto err_reset;

	ret = vdec_h264_mt6765_set_lists(inst, sps, dp, &sh,
					 fb->base_y.dma_addr, mv->dma_addr);
	if (ret)
		goto err_reset;
	vdec_h264_mt6765_set_poc(inst, dp, &sh);
	vdec_h264_mt6765_set_sps_pps(inst, sps, pps, sm);
	vdec_h264_mt6765_set_shdr1(inst, &sh);

	ret = vdec_h264_mt6765_parse_shdr_tail(inst, pps, dp, &sh);
	if (ret)
		goto err_reset;

	ret = vdec_h264_mt6765_start(inst, pps, dp, &sh, fb->base_y.dma_addr,
				     mv->dma_addr,
				     ctx->picinfo.buf_w / 16);
	if (ret)
		goto err_reset;

	ret = mtk_vcodec_wait_for_done_ctx(ctx, MTK_INST_IRQ_RECEIVED,
					   WAIT_INTR_TIMEOUT_MS, MTK_VDEC_CORE);
	if (ret) {
		mt6765_vdec_break(hw);
		goto err_reset;
	}

	done = readl(hw->avld + AVLD_PIC_DONE) & AVLD_PIC_DONE_BIT;
	err = readl(hw->avld + AVLD_ERR_MASK) & readl(hw->avld + AVLD_ERR_STATUS);
	if (err && !(err == 8 && done)) {
		u32 mb = readl(hw->avld + AVLD_ERR_MB);

		mtk_vdec_err(ctx, "pic %u: error %#x at MB (%u,%u), guard %#x",
			     inst->num_pics, err, (mb >> 14) & 0x1ff, mb >> 23,
			     readl(hw->misc + MISC_GUARD_STATUS));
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

static void vdec_h264_mt6765_get_pic_info(struct vdec_h264_mt6765_inst *inst,
					  struct vdec_pic_info *pic)
{
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;

	/* MTK block mode: 16x32 luma tiles, 16x16 interleaved chroma tiles. */
	ctx->picinfo.buf_w = ALIGN(ctx->picinfo.pic_w, 16);
	ctx->picinfo.buf_h = ALIGN(ctx->picinfo.pic_h, 32);
	ctx->picinfo.fb_sz[0] = ctx->picinfo.buf_w * ctx->picinfo.buf_h;
	ctx->picinfo.fb_sz[1] = ctx->picinfo.fb_sz[0] / 2;

	*pic = ctx->picinfo;
}

static int vdec_h264_mt6765_get_param(void *h_vdec, enum vdec_get_param_type type,
				      void *out)
{
	struct vdec_h264_mt6765_inst *inst = h_vdec;
	struct v4l2_rect *cr;

	switch (type) {
	case GET_PARAM_PIC_INFO:
		vdec_h264_mt6765_get_pic_info(inst, out);
		break;
	case GET_PARAM_DPB_SIZE:
		*(unsigned int *)out = V4L2_H264_NUM_DPB_ENTRIES + 1;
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

const struct vdec_common_if vdec_h264_slice_mt6765_if = {
	.init		= vdec_h264_mt6765_init,
	.decode		= vdec_h264_mt6765_decode,
	.get_param	= vdec_h264_mt6765_get_param,
	.deinit		= vdec_h264_mt6765_deinit,
};
