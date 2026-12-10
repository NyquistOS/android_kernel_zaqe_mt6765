// SPDX-License-Identifier: GPL-2.0
/*
 * Firmware backend for codec cores that have no co-processor: there is
 * nothing to load and no IPI, and the capabilities come from platform data.
 */

#include "../decoder/mtk_vcodec_dec_drv.h"
#include "mtk_vcodec_fw_priv.h"

static int mtk_vcodec_none_load_firmware(struct mtk_vcodec_fw *fw)
{
	return 0;
}

static unsigned int mtk_vcodec_none_get_vdec_capa(struct mtk_vcodec_fw *fw)
{
	struct mtk_vcodec_dec_dev *dev = platform_get_drvdata(fw->pdev);

	if (!dev || !dev->vdec_pdata)
		return 0;

	return dev->vdec_pdata->nofw_capability;
}

static unsigned int mtk_vcodec_none_get_venc_capa(struct mtk_vcodec_fw *fw)
{
	return 0;
}

static void *mtk_vcodec_none_map_dm_addr(struct mtk_vcodec_fw *fw, u32 addr)
{
	return NULL;
}

static int mtk_vcodec_none_ipi_register(struct mtk_vcodec_fw *fw, int id,
					mtk_vcodec_ipi_handler handler,
					const char *name, void *priv)
{
	return -ENODEV;
}

static int mtk_vcodec_none_ipi_send(struct mtk_vcodec_fw *fw, int id, void *buf,
				    unsigned int len, unsigned int wait)
{
	return -ENODEV;
}

static void mtk_vcodec_none_release(struct mtk_vcodec_fw *fw)
{
}

static const struct mtk_vcodec_fw_ops mtk_vcodec_none_msg = {
	.load_firmware = mtk_vcodec_none_load_firmware,
	.get_vdec_capa = mtk_vcodec_none_get_vdec_capa,
	.get_venc_capa = mtk_vcodec_none_get_venc_capa,
	.map_dm_addr = mtk_vcodec_none_map_dm_addr,
	.ipi_register = mtk_vcodec_none_ipi_register,
	.ipi_send = mtk_vcodec_none_ipi_send,
	.release = mtk_vcodec_none_release,
};

struct mtk_vcodec_fw *mtk_vcodec_fw_none_init(void *priv, enum mtk_vcodec_fw_use fw_use)
{
	struct platform_device *plat_dev;
	struct mtk_vcodec_fw *fw;

	if (fw_use != DECODER)
		return ERR_PTR(-EINVAL);

	plat_dev = ((struct mtk_vcodec_dec_dev *)priv)->plat_dev;

	fw = devm_kzalloc(&plat_dev->dev, sizeof(*fw), GFP_KERNEL);
	if (!fw)
		return ERR_PTR(-ENOMEM);

	fw->type = NO_FW;
	fw->ops = &mtk_vcodec_none_msg;
	fw->pdev = plat_dev;
	fw->fw_use = fw_use;

	return fw;
}
