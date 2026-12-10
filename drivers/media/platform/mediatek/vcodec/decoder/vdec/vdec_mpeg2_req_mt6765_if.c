// SPDX-License-Identifier: GPL-2.0
/*
 * MPEG-2 stateless decoding on MT6765.
 *
 * MT6765 has no video co-processor, so this backend programs the decoder
 * core directly. Userspace supplies the sequence, picture and quantisation
 * controls and one OUTPUT buffer per picture (frame or field) holding all
 * of its slices, each with its start code. The core parses the slices
 * itself; the driver only provides the picture-level parameters, the
 * quantiser matrices and the reference frames, and decodes one picture
 * per run.
 *
 * Both fields of a frame are decoded into the same capture buffer
 * (V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF).
 *
 * Status: bring-up code. MPEG-2 Main profile 4:2:0 up to 1920x1152. The
 * core also has an MPEG-1 mode, but the V4L2 MPEG-2 controls cannot tell
 * MPEG-1 from MPEG-2, so streams are always decoded with MPEG-2 syntax.
 */

#include <linux/bitfield.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include <asm/unaligned.h>

#include "../mtk_vcodec_dec.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../vdec_drv_base.h"
#include "../vdec_drv_if.h"
#include "vdec_h264_req_common.h"
#include "vdec_mt6765_hw.h"

/* Limits of the stock MPEG-2 decoder (2048x1088 worth of macroblocks). */
#define MT6765_MPEG2_MAX_W		2048
#define MT6765_MPEG2_MAX_H		1152
#define MT6765_MPEG2_MAX_MBS		8704
/* Two reference frames plus the picture being decoded. */
#define MT6765_MPEG2_DPB_SIZE		3

/* VLD registers used by the MPEG-1/2 decoder */
#define VLD_BS_PEEK			0xf0
#define VLD_BS_SHIFT(n)			(4 * (n))	/* read: skip n bits */
#define VLD_BS_SHIFT_MAX		24
#define VLD_PIC				0x88
#define VLD_PIC_STRUCT			GENMASK(31, 30)
#define VLD_PIC_FRAME_PRED_DCT		BIT(29)
#define VLD_PIC_CONCEALMENT_MV		BIT(28)
#define VLD_PIC_Q_SCALE_TYPE		BIT(27)
#define VLD_PIC_TOP_FIELD_FIRST		BIT(26)
#define VLD_PIC_FULL_PEL_FWD		BIT(25)	/* MPEG-1 only */
#define VLD_PIC_FULL_PEL_BWD		BIT(24)	/* MPEG-1 only */
#define VLD_PIC_CODING_TYPE		GENMASK(23, 21)
#define VLD_PIC_INTRA_VLC		BIT(20)
#define VLD_PIC_DC_PRECISION		GENMASK(19, 18)
#define VLD_PIC_ALT_SCAN		BIT(17)
#define VLD_PIC_F_CODE			GENMASK(15, 0)
#define VLD_SEQ				0x90
#define VLD_SEQ_MPEG1			BIT(31)
#define VLD_SEQ_MPEG2			BIT(30)
#define VLD_SEQ_MB_ROWS			GENMASK(27, 20)
#define VLD_SEQ_DEFAULT			0x1ff
#define VLD_CTRL94			0x94
#define VLD_CTRL98			0x98
#define VLD_CTRL9C			0x9c
#define VLD_QMAT_CTRL			0x104
#define VLD_QMAT_INTRA			BIT(8)
#define VLD_QMAT_NON_INTRA		BIT(9)
#define VLD_QMAT_DEFAULT		BIT(10)
#define VLD_PROC_MPEG_DEC_START		0x004000ff

/* MC: two reference/output frame slots and a B output slot */
#define MC_SLOT_Y(i)			(8 * (i))
#define MC_SLOT_C(i)			(8 * (i) + 4)
#define MC_P_PRED			0x18
#define MC_CTRL20			0x20
#define MC_OUT_SEL			0x24	/* slot index, or MC_OUT_SEL_B */
#define MC_OUT_SEL_B			4
#define MC_B_Y				0x9c
#define MC_B_C				0xa0
#define MC_CTRLA60			0xa60

#define MT6765_MPEG2_QMAT_WORDS		16

struct mt6765_mpeg2_buf {
	dma_addr_t y;
	dma_addr_t c;
};

/* The first field of the frame in the held capture buffer. */
struct mt6765_mpeg2_first_field {
	bool valid;
	u64 timestamp;
	unsigned int index;
	u8 structure;
	u8 coding_type;
	struct mt6765_mpeg2_buf fwd;
};

struct vdec_mpeg2_mt6765_inst {
	struct mtk_vcodec_dec_ctx *ctx;
	struct mt6765_vdec_hw hw;

	struct mt6765_mpeg2_first_field first;

	/* MC slot that the next I or P picture is written to. */
	unsigned int slot;

	/* Luma plane size; chroma follows it when both planes are one buffer. */
	u32 luma_size;
	unsigned int width_mbs;
	unsigned int mb_rows;
	unsigned int num_pics;
};

/* ISO/IEC 13818-2 default intra matrix, in zigzag scanning order. */
static const u8 mt6765_mpeg2_default_intra[64] = {
	 8, 16, 16, 19, 16, 19, 22, 22,
	22, 22, 22, 22, 26, 24, 26, 27,
	27, 27, 26, 26, 26, 26, 27, 27,
	27, 29, 29, 29, 34, 34, 34, 29,
	29, 29, 27, 27, 29, 29, 32, 32,
	34, 34, 37, 38, 37, 35, 35, 34,
	35, 38, 38, 40, 40, 40, 48, 48,
	46, 46, 56, 56, 58, 69, 69, 83,
};

static int vdec_mpeg2_mt6765_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_mpeg2_mt6765_inst *inst;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	mt6765_vdec_hw_get(&inst->hw, ctx);
	ctx->drv_handle = inst;

	return 0;
}

static void vdec_mpeg2_mt6765_deinit(void *h_vdec)
{
	kfree(h_vdec);
}

/* Return the offset of the start code of the first slice. */
static int vdec_mpeg2_mt6765_find_slice(const u8 *data, size_t size)
{
	size_t i;

	for (i = 0; i + 3 < size; i++) {
		if (data[i] || data[i + 1] || data[i + 2] != 1)
			continue;
		if (data[i + 3] >= 0x01 && data[i + 3] <= 0xaf)
			return i;
		i += 2;
	}

	return -ENOENT;
}

/*
 * Luma and chroma of a capture buffer. When both planes are one buffer,
 * imported twice, the chroma plane starts right after the luma plane.
 */
static int vdec_mpeg2_mt6765_buf_addr(struct vdec_mpeg2_mt6765_inst *inst,
				      struct vb2_buffer *vb,
				      struct mt6765_mpeg2_buf *buf)
{
	buf->y = vb2_dma_contig_plane_dma_addr(vb, 0);
	buf->c = vb->num_planes > 1 ? vb2_dma_contig_plane_dma_addr(vb, 1) :
				      buf->y;
	if (buf->c == buf->y)
		buf->c = buf->y + inst->luma_size;

	/* Luma is addressed in 512-byte units, chroma in 256-byte units. */
	if (upper_32_bits(buf->y) || upper_32_bits(buf->c) ||
	    (buf->y & 0x1ff) || (buf->c & 0xff))
		return -EINVAL;

	return 0;
}

/*
 * Look up a reference frame by timestamp. A missing reference is replaced
 * by the picture being decoded, so that a broken stream still produces
 * output.
 */
static void vdec_mpeg2_mt6765_get_ref(struct vdec_mpeg2_mt6765_inst *inst,
				      u64 timestamp,
				      const struct mt6765_mpeg2_buf *cur,
				      struct mt6765_mpeg2_buf *ref)
{
	struct vb2_queue *vq;
	struct vb2_buffer *vb;

	vq = v4l2_m2m_get_vq(inst->ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	vb = vb2_find_buffer(vq, timestamp);
	if (vb && !vdec_mpeg2_mt6765_buf_addr(inst, vb, ref))
		return;

	mtk_vdec_debug(inst->ctx, "pic %u: reference %llu not found",
		       inst->num_pics, timestamp);
	*ref = *cur;
}

static int vdec_mpeg2_mt6765_wait_vld_idle(struct mt6765_vdec_hw *hw)
{
	u32 val;

	if (!(readl(hw->vld + VLD_BUSY) & VLD_BUSY_ACTIVE))
		return 0;

	return readl_poll_timeout_atomic(hw->vld + VLD_BUSY, val,
					 val & VLD_BUSY_IDLE, 1, 10000);
}

/* Reset the core into MPEG-1/2 mode. */
static void vdec_mpeg2_mt6765_reset(struct mt6765_vdec_hw *hw)
{
	if (vdec_mpeg2_mt6765_wait_vld_idle(hw))
		dev_warn(hw->dev, "VLD not idle before reset\n");

	writel(0x101, hw->vld + VLD_SRST);
	writel(0x1fe, hw->misc + MISC_SPEC_CON);
	writel(0x7f5a15dd, hw->misc + MISC_FUNC_CON);
	writel(0xfffffffb, hw->misc + MISC_CTRL178);
	writel(0, hw->misc + MISC_SRST);
	writel(1, hw->misc + MISC_SYS_SEL);
	writel(0, hw->vld + VLD_SRST);
	writel(1, hw->misc + MISC_DCM_CON);
	writel(1, hw->misc + MISC_CTRL04);
}

/*
 * Point the bitstream engine at @bs: @len bytes of slices (terminator
 * included) inside a buffer of @room bytes, decoding from @offset bytes in.
 * Unlike AVC, MPEG-1/2 uses the barrel shifter of the VLD block itself.
 */
static int vdec_mpeg2_mt6765_vld_init(struct mt6765_vdec_hw *hw, u32 bs,
				      size_t len, size_t room, size_t offset)
{
	u32 wptr = bs + min_t(size_t, len + 0x240, room);
	u32 ring_end = min((bs + (u32)len) / 64 + 10, (bs + (u32)room) / 64);
	unsigned int bits = offset * 8;
	u32 val;
	int ret;

	writel((bs >> 6) & GENMASK(25, 0), hw->vld + VLD_RING_START);
	writel(ring_end & GENMASK(25, 0), hw->vld + VLD_RING_END);
	writel(bs, hw->vld + VLD_RPTR);
	writel(wptr, hw->vld + VLD_WPTR);
	writel(0x100, hw->vld + VLD_SRST);
	writel(0, hw->vld + VLD_SRST);
	writel(0x30fff, hw->vld + VLD_CTRL9C);
	mt6765_setbits(hw->vld + VLD_FIFO_CTRL, VLD_FIFO_CTRL_BIT28);
	writel(VLD_PROC_FETCH_START, hw->vld + VLD_PROC);

	ret = readl_poll_timeout_atomic(hw->vld + VLD_FETCH_STATUS, val,
					val & VLD_FETCH_DONE, 1, 10000);
	if (ret) {
		dev_err(hw->dev, "bitstream fetch timeout\n");
		return ret;
	}

	writel(VLD_PROC_SHIFTER_INIT, hw->vld + VLD_PROC);
	readl(hw->vld + VLD_BS_PEEK);

	/* Skip to the first slice start code. */
	while (bits) {
		unsigned int step = min_t(unsigned int, bits, VLD_BS_SHIFT_MAX);

		readl(hw->vld + VLD_BS_SHIFT(step));
		bits -= step;
	}
	readl(hw->vld + VLD_BS_PEEK);

	return 0;
}

static void vdec_mpeg2_mt6765_write_qmat(struct mt6765_vdec_hw *hw,
					 unsigned int base, const u8 *coeffs)
{
	unsigned int i;

	for (i = 0; i < MT6765_MPEG2_QMAT_WORDS; i++) {
		unsigned int addr = base + 4 * i;

		writel(0x200 + addr, hw->vld + VLD_SCL_ADDR);
		writel(get_unaligned_be32(coeffs + 4 * i), hw->vld + VLD_SCL_DATA);
		writel(0x100 + addr, hw->vld + VLD_SCL_ADDR);
	}
}

/*
 * The core holds the default matrices itself; it is given only the
 * matrices that differ from them. Both V4L2 and the core use zigzag order,
 * with the first coefficient in the top byte of each word. 4:2:0 streams
 * do not use the chroma matrices.
 */
static void vdec_mpeg2_mt6765_set_qmat(struct mt6765_vdec_hw *hw,
				       const struct v4l2_ctrl_mpeg2_quantisation *q)
{
	bool intra = memcmp(q->intra_quantiser_matrix, mt6765_mpeg2_default_intra,
			    sizeof(mt6765_mpeg2_default_intra));
	bool non_intra = memchr_inv(q->non_intra_quantiser_matrix, 16,
				    sizeof(q->non_intra_quantiser_matrix));
	u32 ctrl = 0;

	if (intra)
		ctrl |= VLD_QMAT_INTRA;
	if (non_intra)
		ctrl |= VLD_QMAT_NON_INTRA;

	writel(0, hw->vld + VLD_QMAT_CTRL);
	writel(ctrl ? ctrl : VLD_QMAT_DEFAULT, hw->vld + VLD_QMAT_CTRL);

	if (intra) {
		vdec_mpeg2_mt6765_write_qmat(hw, 0, q->intra_quantiser_matrix);
		writel(VLD_QMAT_INTRA, hw->vld + VLD_QMAT_CTRL);
	}
	if (non_intra) {
		vdec_mpeg2_mt6765_write_qmat(hw, 0x40, q->non_intra_quantiser_matrix);
		writel(VLD_QMAT_NON_INTRA, hw->vld + VLD_QMAT_CTRL);
	}
}

static void vdec_mpeg2_mt6765_set_pic(struct vdec_mpeg2_mt6765_inst *inst,
				      const struct v4l2_ctrl_mpeg2_picture *pic,
				      u32 pitch_mbs)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	bool field = pic->picture_structure != V4L2_MPEG2_PIC_FRAME;
	u32 w = inst->width_mbs * 16, h = inst->mb_rows * 16;
	u32 f_code, val;

	f_code = (pic->f_code[0][0] & 0xf) << 12 | (pic->f_code[0][1] & 0xf) << 8 |
		 (pic->f_code[1][0] & 0xf) << 4 | (pic->f_code[1][1] & 0xf);

	val = FIELD_PREP(VLD_PIC_STRUCT, pic->picture_structure) |
	      FIELD_PREP(VLD_PIC_CODING_TYPE, pic->picture_coding_type) |
	      FIELD_PREP(VLD_PIC_DC_PRECISION, pic->intra_dc_precision) |
	      FIELD_PREP(VLD_PIC_F_CODE, f_code);
	if (pic->flags & V4L2_MPEG2_PIC_FLAG_FRAME_PRED_DCT)
		val |= VLD_PIC_FRAME_PRED_DCT;
	if (pic->flags & V4L2_MPEG2_PIC_FLAG_CONCEALMENT_MV)
		val |= VLD_PIC_CONCEALMENT_MV;
	if (pic->flags & V4L2_MPEG2_PIC_FLAG_Q_SCALE_TYPE)
		val |= VLD_PIC_Q_SCALE_TYPE;
	if (pic->flags & V4L2_MPEG2_PIC_FLAG_TOP_FIELD_FIRST)
		val |= VLD_PIC_TOP_FIELD_FIRST;
	if (pic->flags & V4L2_MPEG2_PIC_FLAG_INTRA_VLC)
		val |= VLD_PIC_INTRA_VLC;
	if (pic->flags & V4L2_MPEG2_PIC_FLAG_ALT_SCAN)
		val |= VLD_PIC_ALT_SCAN;
	writel(val, hw->vld + VLD_PIC);

	writel(VLD_SEQ_MPEG2 | FIELD_PREP(VLD_SEQ_MB_ROWS, inst->mb_rows) |
	       VLD_SEQ_DEFAULT, hw->vld + VLD_SEQ);
	writel((field ? h / 2 : h) << 16 | w, hw->top + VLDTOP_PIC_PIX_SIZE);
	writel(pitch_mbs, hw->mc + MC_PITCH_MB2);
}

/*
 * Program the frame slots. I and P pictures go to slot inst->slot, whose
 * partner slot holds the forward reference; the slots alternate like they
 * do in the stock driver. B pictures read the forward reference from slot
 * 0 and the backward one from slot 1 and are written to the B slot.
 *
 * The second field of a P frame gets the frame being decoded in the
 * partner slot when the first field was intra coded, and otherwise the
 * forward reference of the first field, as the stock driver does.
 */
static void vdec_mpeg2_mt6765_set_bufs(struct vdec_mpeg2_mt6765_inst *inst,
				       const struct v4l2_ctrl_mpeg2_picture *pic,
				       const struct mt6765_mpeg2_buf *cur,
				       const struct mt6765_mpeg2_buf *fwd,
				       const struct mt6765_mpeg2_buf *bwd,
				       bool second)
{
	struct mt6765_vdec_hw *hw = &inst->hw;
	const struct mt6765_mpeg2_buf *s0, *s1;
	unsigned int sel = inst->slot;
	u32 luma = inst->luma_size;
	dma_addr_t lo, hi;

	switch (pic->picture_coding_type) {
	case V4L2_MPEG2_PIC_CODING_TYPE_P:
		if (second)
			fwd = inst->first.coding_type == V4L2_MPEG2_PIC_CODING_TYPE_P ?
			      &inst->first.fwd : cur;
		s0 = inst->slot ? fwd : cur;
		s1 = inst->slot ? cur : fwd;
		break;
	case V4L2_MPEG2_PIC_CODING_TYPE_B:
		s0 = fwd;
		s1 = bwd;
		sel = MC_OUT_SEL_B;
		break;
	default:
		s0 = cur;
		s1 = cur;
		break;
	}

	writel(0, hw->mc + MC_OUT_EN);
	writel(0, hw->mc + MC_CTRLA60);
	writel(lower_32_bits(s0->y) >> 9, hw->mc + MC_SLOT_Y(0));
	writel(lower_32_bits(s0->c) >> 8, hw->mc + MC_SLOT_C(0));
	writel(lower_32_bits(s1->y) >> 9, hw->mc + MC_SLOT_Y(1));
	writel(lower_32_bits(s1->c) >> 8, hw->mc + MC_SLOT_C(1));
	if (sel == MC_OUT_SEL_B) {
		writel(lower_32_bits(cur->y) >> 9, hw->mc + MC_B_Y);
		writel(lower_32_bits(cur->c) >> 8, hw->mc + MC_B_C);
	}
	writel(pic->picture_coding_type == V4L2_MPEG2_PIC_CODING_TYPE_P,
	       hw->mc + MC_P_PRED);

	writel(0x01000000, hw->mc + MC_CTRL920);
	writel(BIT(28), hw->pp + PP_CTRL3C);

	/* Write-range guard around the output picture. */
	lo = min(cur->y, cur->c);
	hi = max(cur->y + luma, cur->c + luma / 2);
	writel(lower_32_bits(hi) >> 4, hw->mc + MC_OUT_END);
	writel(lower_32_bits(lo) >> 4, hw->mc + MC_OUT_START);
	writel(1, hw->mc + MC_OUT_GUARD_EN);

	writel(0, hw->mc + MC_CTRL20);
	writel(sel, hw->mc + MC_OUT_SEL);
	writel(inst->width_mbs * 16, hw->mc + MC_PIC_W);
	writel(inst->mb_rows * 16, hw->mc + MC_PIC_H);
}

static int vdec_mpeg2_mt6765_check(struct vdec_mpeg2_mt6765_inst *inst,
				   const struct v4l2_ctrl_mpeg2_sequence *seq,
				   const struct v4l2_ctrl_mpeg2_picture *pic)
{
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;

	if (seq->chroma_format != 1 ||
	    pic->picture_coding_type < V4L2_MPEG2_PIC_CODING_TYPE_I ||
	    pic->picture_coding_type > V4L2_MPEG2_PIC_CODING_TYPE_B)
		return -EOPNOTSUPP;
	if (pic->picture_structure < V4L2_MPEG2_PIC_TOP_FIELD ||
	    pic->picture_structure > V4L2_MPEG2_PIC_FRAME ||
	    pic->intra_dc_precision > 3)
		return -EINVAL;

	inst->width_mbs = DIV_ROUND_UP(seq->horizontal_size, 16);
	if (seq->flags & V4L2_MPEG2_SEQ_FLAG_PROGRESSIVE)
		inst->mb_rows = DIV_ROUND_UP(seq->vertical_size, 16);
	else
		inst->mb_rows = 2 * DIV_ROUND_UP(seq->vertical_size, 32);

	if (!inst->width_mbs || !inst->mb_rows ||
	    seq->horizontal_size > MT6765_MPEG2_MAX_W ||
	    seq->vertical_size > MT6765_MPEG2_MAX_H ||
	    inst->width_mbs * inst->mb_rows > MT6765_MPEG2_MAX_MBS)
		return -EOPNOTSUPP;

	if (inst->width_mbs * 16 > ctx->picinfo.buf_w ||
	    inst->mb_rows * 16 > ctx->picinfo.buf_h)
		return -EINVAL;

	return 0;
}

static int vdec_mpeg2_mt6765_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
				    struct vdec_fb *unused, bool *res_chg)
{
	struct vdec_mpeg2_mt6765_inst *inst = h_vdec;
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	struct mt6765_vdec_hw *hw = &inst->hw;
	const struct v4l2_ctrl_mpeg2_sequence *seq;
	const struct v4l2_ctrl_mpeg2_picture *pic;
	const struct v4l2_ctrl_mpeg2_quantisation *quant;
	struct mt6765_mpeg2_buf cur, fwd, bwd;
	struct mtk_video_dec_buf *src, *dst;
	struct vb2_buffer *dst_vb;
	struct vdec_fb *fb;
	bool field, second;
	size_t bs_room;
	int offset, ret;
	u8 *tail;

	*res_chg = false;

	/* Flush: forget any unpaired field. */
	if (!bs) {
		inst->first.valid = false;
		return 0;
	}

	fb = ctx->dev->vdec_pdata->get_cap_buffer(ctx);
	if (!fb)
		return -ENOMEM;

	src = container_of(bs, struct mtk_video_dec_buf, bs_buffer);
	dst = container_of(fb, struct mtk_video_dec_buf, frame_buffer);
	dst_vb = &dst->m2m_buf.vb.vb2_buf;
	v4l2_m2m_buf_copy_metadata(&src->m2m_buf.vb, &dst->m2m_buf.vb, true);

	seq = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_MPEG2_SEQUENCE);
	pic = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_MPEG2_PICTURE);
	quant = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_MPEG2_QUANTISATION);
	if (IS_ERR(seq) || IS_ERR(pic) || IS_ERR(quant))
		return -EINVAL;

	ret = vdec_mpeg2_mt6765_check(inst, seq, pic);
	if (ret)
		goto err_field;

	/*
	 * The core finds chroma through its own address, but an aliased
	 * buffer must hold both planes.
	 */
	inst->luma_size = ctx->q_data[MTK_Q_DATA_DST].sizeimage[0];
	if (fb->base_c.dma_addr == fb->base_y.dma_addr &&
	    vb2_plane_size(dst_vb, 0) <
	    inst->luma_size + ctx->q_data[MTK_Q_DATA_DST].sizeimage[1]) {
		ret = -EINVAL;
		goto err_field;
	}
	ret = vdec_mpeg2_mt6765_buf_addr(inst, dst_vb, &cur);
	if (ret || upper_32_bits(bs->dma_addr)) {
		ret = -EINVAL;
		goto err_field;
	}

	field = pic->picture_structure != V4L2_MPEG2_PIC_FRAME;
	second = field && inst->first.valid &&
		 inst->first.index == dst_vb->index &&
		 inst->first.timestamp == dst_vb->timestamp &&
		 inst->first.structure != pic->picture_structure;

	vdec_mpeg2_mt6765_get_ref(inst, pic->forward_ref_ts, &cur, &fwd);
	vdec_mpeg2_mt6765_get_ref(inst, pic->backward_ref_ts, &cur, &bwd);

	/* Terminate the picture so the core stops at the end of it. */
	bs_room = vb2_plane_size(&src->m2m_buf.vb.vb2_buf, 0);
	if (bs->size + MT6765_VDEC_BS_PADDING > bs_room) {
		mtk_vdec_err(ctx, "bitstream buffer needs %u bytes of padding",
			     MT6765_VDEC_BS_PADDING);
		ret = -EINVAL;
		goto err_field;
	}
	tail = (u8 *)bs->va + bs->size;
	tail[0] = 0;
	tail[1] = 0;
	tail[2] = 1;
	tail[3] = 0xb7;		/* sequence_end_code */
	memset(tail + 4, 0, 4);

	offset = vdec_mpeg2_mt6765_find_slice(bs->va, bs->size);
	if (offset < 0) {
		ret = offset;
		goto err_field;
	}

	ret = mt6765_vdec_select(hw);
	if (ret)
		goto err_field;
	vdec_mpeg2_mt6765_reset(hw);

	ret = vdec_mpeg2_mt6765_vld_init(hw, lower_32_bits(bs->dma_addr),
					 bs->size + 4, bs_room, offset);
	if (ret)
		goto err_reset;

	vdec_mpeg2_mt6765_set_pic(inst, pic, ctx->picinfo.buf_w / 16);
	vdec_mpeg2_mt6765_set_qmat(hw, quant);
	writel(0x1ff, hw->vld + VLD_CTRL94);
	writel(0x3ff, hw->vld + VLD_CTRL98);
	vdec_mpeg2_mt6765_set_bufs(inst, pic, &cur, &fwd, &bwd, second);

	writel(VLD_PROC_MPEG_DEC_START, hw->vld + VLD_PROC);

	ret = mtk_vcodec_wait_for_done_ctx(ctx, MTK_INST_IRQ_RECEIVED,
					   WAIT_INTR_TIMEOUT_MS, MTK_VDEC_CORE);
	if (ret) {
		mtk_vdec_err(ctx, "pic %u: timeout at MB (%u,%u)", inst->num_pics,
			     readl(hw->mc + MC_MB_X), readl(hw->mc + MC_MB_Y));
		mt6765_vdec_break(hw);
	}

	/* The slots move on after every I or P picture, as in the stock driver. */
	if (pic->picture_coding_type != V4L2_MPEG2_PIC_CODING_TYPE_B)
		inst->slot ^= 1;

	if (field && !second && !ret) {
		inst->first.valid = true;
		inst->first.timestamp = dst_vb->timestamp;
		inst->first.index = dst_vb->index;
		inst->first.structure = pic->picture_structure;
		inst->first.coding_type = pic->picture_coding_type;
		inst->first.fwd = fwd;
	} else {
		inst->first.valid = false;
	}

	inst->num_pics++;
	if (ret)
		goto err_reset;

	return 0;

err_reset:
	writel(0x101, hw->vld + VLD_SRST);
	writel(0, hw->vld + VLD_SRST);
err_field:
	inst->first.valid = false;
	mtk_vdec_err(ctx, "pic %u: decode failed (%d)", inst->num_pics, ret);
	return ret;
}

static void vdec_mpeg2_mt6765_get_pic_info(struct vdec_mpeg2_mt6765_inst *inst,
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

static int vdec_mpeg2_mt6765_get_param(void *h_vdec, enum vdec_get_param_type type,
				       void *out)
{
	struct vdec_mpeg2_mt6765_inst *inst = h_vdec;
	struct v4l2_rect *cr;

	switch (type) {
	case GET_PARAM_PIC_INFO:
		vdec_mpeg2_mt6765_get_pic_info(inst, out);
		break;
	case GET_PARAM_DPB_SIZE:
		*(unsigned int *)out = MT6765_MPEG2_DPB_SIZE;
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

const struct vdec_common_if vdec_mpeg2_slice_mt6765_if = {
	.init		= vdec_mpeg2_mt6765_init,
	.decode		= vdec_mpeg2_mt6765_decode,
	.get_param	= vdec_mpeg2_mt6765_get_param,
	.deinit		= vdec_mpeg2_mt6765_deinit,
};
