/* drivers/video/fbdev/msm/mdss_diag.c  (Display Driver)
 *
 * Copyright (C) 2014 SHARP CORPORATION
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */
#include <linux/kernel.h>
#include <linux/string.h>
#include <soc/qcom/sh_smem.h>
#include "mdss_dsi.h"
#include "mdss_diag.h"
#include "msm_mdss_context.h"

#define MDSS_DIAG_DSI_MAX_CMDS_CNT       (512)
#define MDSS_DIAG_DSI_ONE_PAYLOAD_LENGTH (4)
#define MDSS_DIAG_DSI_PAYLOADS_LENGHTH   (MDSS_DIAG_DSI_MAX_CMDS_CNT * MDSS_DIAG_DSI_ONE_PAYLOAD_LENGTH)
#define MDSS_DIAG_DEFAULT_PAGE 0x10

struct mdss_diag_panel_pad {
	unsigned char page;
	unsigned char addr;
	unsigned char data;
};

struct mdss_diag_pad_item {
	struct mdss_diag_panel_pad *pad;
	size_t len;
};

#include "mdss_diag_hayabusa.h"

struct mdss_gmm_kerl_ctx {
	/* gmm adjusted status */
	unsigned char			gmm_adj_status;
	/* gmm/volt/other data(used by post_on_cmd) */
	struct hayabusa_gmm_volt	gmm_volt_adjusted;
	int				cmds_cnt;
	struct dsi_cmd_desc		cmds[MDSS_DIAG_DSI_MAX_CMDS_CNT];
	int				free_payload_pos;
	char				cmds_payloads[MDSS_DIAG_DSI_PAYLOADS_LENGHTH];
};

static struct {
	bool initialized;
	struct mdss_flicker_ctx mdss_flicker_ctx;
	struct mdss_gmm_kerl_ctx mdss_gmm_ctx;
} mdss_diag_ctx;

static int mdss_diag_panel_dcs_write0(struct mdss_panel_data *pdata, char addr)
{
	int ret = 0;
	struct dcs_cmd_req cmdreq;
	struct dsi_cmd_desc dsc;
	char payload[2];
	struct mdss_dsi_ctrl_pdata *ctrl_pdata = NULL;
	ctrl_pdata = container_of(pdata, struct mdss_dsi_ctrl_pdata,
				panel_data);

	memset(&payload, 0, sizeof(payload));
	payload[0] = addr;
	payload[1] = 0x00;

	memset(&dsc, 0, sizeof(dsc));
	dsc.dchdr.dtype = DTYPE_DCS_WRITE;
	dsc.dchdr.last = 1;
	dsc.dchdr.vc = 0;
	dsc.dchdr.ack = 0;
	dsc.dchdr.wait = 0;
	dsc.dchdr.dlen = 1;
	dsc.payload = payload;

	memset(&cmdreq, 0, sizeof(cmdreq));
	cmdreq.cmds = &dsc;
	cmdreq.cmds_cnt = 1;
	cmdreq.flags = CMD_CLK_CTRL | CMD_REQ_COMMIT | CMD_REQ_LP_MODE;
	cmdreq.rlen = 0;
	cmdreq.rbuf = NULL;
	cmdreq.cb = NULL;

	ret = mdss_dsi_cmdlist_put(ctrl_pdata, &cmdreq);

	if (ret <= 0) {
		pr_err("%s: failed to mdss_dsi_cmdlist_put\n",
			__func__);
		ret = -EIO;
	} else {
		ret = 0;
	}
	return ret;
}

static int mdss_diag_panel_dcs_write1(struct mdss_panel_data *pdata,
				char addr,
				char data)
{
	int ret = 0;
	struct dcs_cmd_req cmdreq;
	struct dsi_cmd_desc dsc;
	char payload[2];
	struct mdss_dsi_ctrl_pdata *ctrl_pdata = NULL;
	ctrl_pdata = container_of(pdata, struct mdss_dsi_ctrl_pdata,
				panel_data);

	memset(&payload, 0, sizeof(payload));
	payload[0] = addr;
	payload[1] = data;

	memset(&dsc, 0, sizeof(dsc));
	dsc.dchdr.dtype = DTYPE_DCS_WRITE1;
	dsc.dchdr.last = 1;
	dsc.dchdr.vc = 0;
	dsc.dchdr.ack = 0;
	dsc.dchdr.wait = 0;
	dsc.dchdr.dlen = 2;
	dsc.payload = payload;

	memset(&cmdreq, 0, sizeof(cmdreq));
	cmdreq.cmds = &dsc;
	cmdreq.cmds_cnt = 1;
	cmdreq.flags = CMD_CLK_CTRL | CMD_REQ_COMMIT | CMD_REQ_LP_MODE;
	cmdreq.rlen = 0;
	cmdreq.rbuf = NULL;
	cmdreq.cb = NULL;

	ret = mdss_dsi_cmdlist_put(ctrl_pdata, &cmdreq);

	if (ret <= 0) {
		pr_err("%s: failed to mdss_dsi_cmdlist_put\n",
			__func__);
		ret = -EIO;
	} else {
		ret = 0;
	}
	return ret;
}

static int mdss_diag_panel_switch_panel_page(struct mdss_panel_data *pdata,
				char page)
{
	char pageaddr = 0xFF;
	return mdss_diag_panel_dcs_write1(pdata, pageaddr, page);
}

static int mdss_diag_panel_dispon(struct mdss_panel_data *pdata)
{
	return mdss_diag_panel_dcs_write0(pdata, 0x29);
}

static int mdss_diag_hayabusa_calc_vcom(struct mdss_vcom in, struct mdss_hayabusa_vcom *out, unsigned short vcomoffset)
{
	unsigned short tmp;
	unsigned short vcomadj;
	unsigned short vcomdcoff;

	pr_debug("%s: vcom=0x%04x vcom_low=0x%04x vcom_offset=0x%04x\n", __func__, in.vcom, in.vcom_low, vcomoffset);

	if (out == NULL) {
		pr_err("%s: <NULL_POINTER> out.\n", __func__);
		return -EPERM;
	}

	vcomadj = in.vcom + vcomoffset;
	if (vcomadj > VCOM_MAX) {
		vcomadj = VCOM_MAX;
	}
#if (VCOM_MIN > 0)
	if (vcomadj < VCOM_MIN) {
		vcomadj = VCOM_MIN;
	}
#endif
	pr_debug("%s: vcomadj=0x%04x\n", __func__, vcomadj);

	out->vcom1_l = vcomadj & 0xFF;
	out->vcom2_l = out->vcom1_l;
	out->vcom12_h = 0x00;
	if ((vcomadj >> 8) & 0x01) {
		out->vcom12_h |= 0x03;
	}

	pr_debug("%s: VCOM1_L=0x%02x VCOM2_L=0x%02x VCOM12_H=0x%02x\n", __func__, out->vcom1_l, out->vcom2_l, out->vcom12_h);

	vcomdcoff = (vcomadj + 1) / 2;

	if (in.vcom_low >= in.vcom) {
		tmp = ((in.vcom_low - in.vcom) & 0x0F);
	} else {
		tmp = (((in.vcom - in.vcom_low - 1) & 0x0F) | 0x10);
	}
	out->lpvcom1 = ((tmp & 0x1F) | 0x60);
	out->lpvcom2 = ((tmp & 0x1F) | 0x40);

	out->vcomoff_l = (unsigned char) (vcomdcoff & 0xFF);

	if (vcomdcoff & 0x100) {
		out->vcomoff_h = (unsigned char) (0xA0);
	} else {
		out->vcomoff_h = (unsigned char) (0x80);
	}

	pr_debug("%s: LPVCOM1=0x%02x LPVCOM2=0x%02x VCOMOFF_L=0x%02x VCOMOFF_H=0x%02x", __func__, out->lpvcom1, out->lpvcom2,
		out->vcomoff_l, out->vcomoff_h);

	return 0;
}

static int mdss_diag_send_flicker(struct mdss_dsi_ctrl_pdata *ctrl, struct mdss_hayabusa_vcom vcom)
{
	int ret = 0;
	struct dcs_cmd_req cmdreq;
	unsigned char addr_value[][2] = {
		{0xFF, 0x20},
		{0x13, 0x00},
		{0x14, 0x00},
		{0x15, 0x00},
		{0x5A, 0x00},
		{0x5B, 0x00},
		{0x5C, 0x00},
		{0x5E, 0x00},
	};

	struct dsi_cmd_desc flicker_cmd[] = {
		{{DTYPE_DCS_WRITE1, 1, 0, 0, 1, 2}, addr_value[0]},
		{{DTYPE_DCS_WRITE1, 1, 0, 0, 1, 2}, addr_value[1]},
		{{DTYPE_DCS_WRITE1, 1, 0, 0, 1, 2}, addr_value[2]},
		{{DTYPE_DCS_WRITE1, 1, 0, 0, 1, 2}, addr_value[3]},
		{{DTYPE_DCS_WRITE1, 1, 0, 0, 1, 2}, addr_value[4]},
		{{DTYPE_DCS_WRITE1, 1, 0, 0, 1, 2}, addr_value[5]},
		{{DTYPE_DCS_WRITE1, 1, 0, 0, 1, 2}, addr_value[6]},
		{{DTYPE_DCS_WRITE1, 1, 0, 0, 1, 2}, addr_value[7]},
	};

	addr_value[1][1] = vcom.vcom1_l;
	addr_value[2][1] = vcom.vcom2_l;
	addr_value[3][1] = vcom.vcom12_h;
	addr_value[4][1] = vcom.lpvcom1;
	addr_value[5][1] = vcom.lpvcom2;
	addr_value[6][1] = vcom.vcomoff_l;
	addr_value[7][1] = vcom.vcomoff_h;

	memset(&cmdreq, 0, sizeof(cmdreq));
	cmdreq.cmds = flicker_cmd;
	cmdreq.cmds_cnt = ARRAY_SIZE(flicker_cmd);
	cmdreq.flags = CMD_REQ_COMMIT | CMD_CLK_CTRL | CMD_REQ_LP_MODE;
	cmdreq.rlen = 0;
	cmdreq.cb = NULL;
	ret = mdss_dsi_cmdlist_put(ctrl, &cmdreq);

	pr_debug("%s:end ret=%d\n", __func__, ret);
	if (ret > 0) {
		ret = 0;
	}
	return ret;
}

static void mdss_diag_panel_clear_cmds(void)
{
	struct mdss_gmm_kerl_ctx *gmm_ctx = &mdss_diag_ctx.mdss_gmm_ctx;
	/* clear dsi cmds structure and payload buffer */
	memset(&gmm_ctx->cmds, 0, sizeof(gmm_ctx->cmds));
	memset(&gmm_ctx->cmds_payloads, 0,
			sizeof(gmm_ctx->cmds_payloads));
	gmm_ctx->cmds_cnt = 0;
	gmm_ctx->free_payload_pos = 0;
}

static bool mdss_diag_panel_add_cmd(char addr, int datalen, char *data)
{
	struct dsi_cmd_desc *dsc = NULL;
	char *payload = NULL;
	struct mdss_gmm_kerl_ctx *gmm_ctx = &mdss_diag_ctx.mdss_gmm_ctx;

	pr_debug("%s: addr=0x%02x, datalen=%d, data[0] = 0x%02x\n",
			__func__, addr, datalen, data[0]);

	if (gmm_ctx->cmds_cnt >= MDSS_DIAG_DSI_MAX_CMDS_CNT) {
		pr_err("%s: failed to add: addr(0x%02x), datalen(%d),"
			" data[0](0x%02x) cmdcnt(%d)\n",
			__func__, addr, datalen, data[0],
			gmm_ctx->cmds_cnt);
		return false;
	}

	if (gmm_ctx->free_payload_pos + (datalen + 1)
		>= MDSS_DIAG_DSI_PAYLOADS_LENGHTH) {
		pr_err("%s: failed to add: addr(0x%02x), datalen(%d), "
			"data[0](0x%02x) free_payload_cnt(%d)\n",
			__func__, addr, datalen, data[0],
			MDSS_DIAG_DSI_PAYLOADS_LENGHTH
				 - gmm_ctx->free_payload_pos);
		return false;
	}

	payload = &gmm_ctx->cmds_payloads[gmm_ctx->free_payload_pos];
	*payload = addr;
	memcpy(payload + 1, data, datalen);

	dsc = &gmm_ctx->cmds[gmm_ctx->cmds_cnt];
	memset(dsc, 0, sizeof(*dsc));
	dsc->dchdr.dtype = DTYPE_DCS_WRITE1;
	dsc->dchdr.last = 0;
	dsc->dchdr.vc = 0;
	dsc->dchdr.ack = 0;
	dsc->dchdr.wait = 0;
	dsc->dchdr.dlen = (datalen + 1);
	dsc->payload = payload;

	gmm_ctx->cmds_cnt++;
	gmm_ctx->free_payload_pos += (datalen + 1); /* addr + data */

	return true;
}

static int mdss_diag_panel_make_gmm_volt_cmds(void)
{
	int ret = 0;
	size_t paditemlen = ARRAY_SIZE(mdss_diag_hayabusa_gmm_volt_pads);
	const struct mdss_diag_pad_item *paditems = mdss_diag_hayabusa_gmm_volt_pads;
	size_t paditempos = 0;
	char lastpage = 0;
	char lastpagepayload[2]    = {0xFF, 0x00};
	bool added_all = true;

	pr_debug("%s: in\n", __func__);
	for (paditempos = 0; paditempos < paditemlen; paditempos++) {
		struct mdss_diag_panel_pad *pad
			 = paditems[paditempos].pad;
		size_t padlen = paditems[paditempos].len;
		size_t padpos = 0;

		for (padpos = 0; padpos < padlen; padpos++) {
			/* add change page cmd, when page changes */
			if (lastpage != pad[padpos].page) {
				lastpage = pad[padpos].page;
				lastpagepayload[1] = lastpage;
				added_all &= mdss_diag_panel_add_cmd(
					lastpagepayload[0], 1,
					&lastpagepayload[1]);
			}

			/* add cmd (gmm or volt and other) */
			added_all &= mdss_diag_panel_add_cmd(
				pad[padpos].addr, 1, &pad[padpos].data);
		}
	}

	if (!added_all) {
		pr_err("%s: failed to add dsicmd\n", __func__);
		ret = -EINVAL;
	}
	pr_debug("%s: out ret = %d, added_all=%d\n", __func__, ret, added_all);
	return ret;
}

static void mdss_diag_panel_copy_gmm_to_pad(int paddlen,
				struct mdss_diag_panel_pad *pad,
				unsigned short *gmm)
{
	int paddatapos = 0;
	int gmmpos = 0;
	while(paddatapos < paddlen) {
		pad[paddatapos++].data = ((gmm[gmmpos] >> 8) & 0x0003);
		pad[paddatapos++].data = (gmm[gmmpos++] & 0x00FF);
	}
}

static void mdss_diag_hayabusa_update_gmm_pad(
				struct hayabusa_gmm_volt *gmm_volt)
{
	pr_debug("%s: in\n", __func__);

	/* update gmmR */
	mdss_diag_panel_copy_gmm_to_pad(
			ARRAY_SIZE(mdss_diag_hayabusa_gmm_R),
			mdss_diag_hayabusa_gmm_R,
			gmm_volt->gmmR);

	/* update gmmG */
	mdss_diag_panel_copy_gmm_to_pad(
			ARRAY_SIZE(mdss_diag_hayabusa_gmm_G),
			mdss_diag_hayabusa_gmm_G,
			gmm_volt->gmmG);

	/* update gmmB */
	mdss_diag_panel_copy_gmm_to_pad(
			ARRAY_SIZE(mdss_diag_hayabusa_gmm_B),
			mdss_diag_hayabusa_gmm_B,
			gmm_volt->gmmB);

	pr_debug("%s: out\n", __func__);
}

static void mdss_diag_hayabusa_update_volt_pad(
				struct hayabusa_gmm_volt *gmm_volt)
{
	int cnt = 0;
	pr_debug("%s: in\n", __func__);

	/* update voltage */
	mdss_diag_hayabusa_volt[cnt++].data = gmm_volt->vgh;
	mdss_diag_hayabusa_volt[cnt++].data = gmm_volt->vgl;
	mdss_diag_hayabusa_volt[cnt++].data = gmm_volt->gvddp;
	mdss_diag_hayabusa_volt[cnt++].data = gmm_volt->gvddn;
	mdss_diag_hayabusa_volt[cnt++].data = gmm_volt->gvddp2;
	mdss_diag_hayabusa_volt[cnt++].data = gmm_volt->vgho;
	mdss_diag_hayabusa_volt[cnt].data   = gmm_volt->vglo;

	pr_debug("%s: out\n", __func__);
}

static void mdss_diag_hayabusa_update_advgmm_pad(
				struct hayabusa_gmm_volt *gmm_volt)
{
	int cnt = 0;
	int len = ARRAY_SIZE(gmm_volt->adv_gmm);
	pr_debug("%s: in\n", __func__);

	/* update advanced gmm */
	for (cnt = 0; cnt < len; ++cnt) {
		mdss_diag_hayabusa_advgmm[cnt].data = gmm_volt->adv_gmm[cnt];
	}

	pr_debug("%s: out\n", __func__);
}

static int mdss_diag_panel_kickoff_cmds_sub(struct mdss_panel_data *pdata)
{
	int ret = 0;
	struct dcs_cmd_req cmdreq;
	struct mdss_dsi_ctrl_pdata *ctrl_pdata = NULL;
	struct mdss_gmm_kerl_ctx *gmm_ctx = &mdss_diag_ctx.mdss_gmm_ctx;

	pr_debug("%s: added_cmds=%d\n", __func__, gmm_ctx->cmds_cnt);
	if ((!gmm_ctx->cmds_cnt)
		|| (gmm_ctx->cmds_cnt > MDSS_DIAG_DSI_MAX_CMDS_CNT))
		return 0;

	ctrl_pdata = container_of(pdata, struct mdss_dsi_ctrl_pdata,
				panel_data);

	gmm_ctx->cmds[gmm_ctx->cmds_cnt-1].dchdr.last = 1;

	memset(&cmdreq, 0, sizeof(cmdreq));
	cmdreq.cmds = gmm_ctx->cmds;
	cmdreq.cmds_cnt = gmm_ctx->cmds_cnt;
	cmdreq.flags = CMD_REQ_COMMIT | CMD_CLK_CTRL | CMD_REQ_LP_MODE;
	cmdreq.rlen = 0;
	cmdreq.rbuf = NULL;
	cmdreq.cb = NULL;

	ret = mdss_dsi_cmdlist_put(ctrl_pdata, &cmdreq);

	if (ret < 0) {
		pr_err("%s: failed to mdss_dsi_cmdlist_put\n",
			__func__);
	}
	pr_debug("%s: out ret=%d\n", __func__, ret);
	return ret;
}

static int mdss_diag_set_flicker_if_adjusted(struct mdss_dsi_ctrl_pdata *ctrl)
{
	int ret;
	struct mdss_flicker_ctx *flicker_ctx = &mdss_diag_ctx.mdss_flicker_ctx;
	struct mdss_hayabusa_vcom out;

	if (!IS_FLICKER_ADJUSTED(flicker_ctx->nvram)) {
		pr_debug("%s:flicker not adjusted\n", __func__);
		return 0;
	}

	memset(&out, 0, sizeof(out));
	ret = mdss_diag_hayabusa_calc_vcom(flicker_ctx->vcom, &out, 0);
	if (ret)
		return ret;

	return mdss_diag_send_flicker(ctrl, out);
}

static int mdss_diag_set_panel_gmm(struct mdss_panel_data *pdata)
{
	int ret;
	struct mdss_gmm_kerl_ctx *gmm_ctx = &mdss_diag_ctx.mdss_gmm_ctx;

	if (gmm_ctx->gmm_adj_status != MDSS_GMM_ADJ_STATUS_OK) {
		pr_debug("%s: gmm is not adjusted\n", __func__);
		return 0;
	}

	/* update pad from adjusted gmm */
	mdss_diag_hayabusa_update_gmm_pad(&gmm_ctx->gmm_volt_adjusted);
	mdss_diag_hayabusa_update_volt_pad(&gmm_ctx->gmm_volt_adjusted);
	mdss_diag_hayabusa_update_advgmm_pad(&gmm_ctx->gmm_volt_adjusted);

	/* refresh dsi cmds buffer */
	mdss_diag_panel_clear_cmds();

	/* build dsi cmds from pad(gmm/volt/other) */
	ret = mdss_diag_panel_make_gmm_volt_cmds();
	if (ret)
		return ret;

	/* send gmm/volt/other cmds to panel H/W */
	ret = mdss_diag_panel_kickoff_cmds_sub(pdata);
	if (ret < 0) {
		pr_err("%s: failed to send gmm adj_staus=0x%02x\n",
			__func__, gmm_ctx->gmm_adj_status);
		return ret;
	}

	return 0;
}

static void mdss_diag_init_adjustable_params(void)
{
	sharp_smem_common_type *smem;
	struct shdisp_boot_context *shdisp_boot_ctx;

	BUILD_BUG_ON(sizeof(struct shdisp_boot_context) >
			sizeof(smem->shdisp_data_buf));

	if (mdss_diag_ctx.initialized)
		return;

	smem = sh_smem_get_common_address();
	if (!smem) {
		pr_err("%s: failed to sh_smem_get_common_address()\n",
			__func__);
		return;
	}

	shdisp_boot_ctx = (struct shdisp_boot_context *)smem->shdisp_data_buf;

	mdss_diag_ctx.mdss_flicker_ctx = shdisp_boot_ctx->flicker_ctx;
	mdss_diag_ctx.mdss_gmm_ctx.gmm_adj_status =
			shdisp_boot_ctx->gmmvolt_ctx.status;
	mdss_diag_ctx.mdss_gmm_ctx.gmm_volt_adjusted =
			shdisp_boot_ctx->gmmvolt_ctx.gmm_volt.hayabusa;
	mdss_diag_ctx.initialized = true;
}

int mdss_diag_panel_trim(struct mdss_panel_data *pdata)
{
	sharp_smem_common_type *smem;
	struct shdisp_boot_context *shdisp_boot_ctx;
	int ret;

	smem = sh_smem_get_common_address();
	if (!smem) {
		pr_err("%s: failed to sh_smem_get_common_address()\n",
			__func__);
		return -ENODEV;
	}

	shdisp_boot_ctx = (struct shdisp_boot_context *)smem->shdisp_data_buf;
	if (!shdisp_boot_ctx->panel_trim ||
	    shdisp_boot_ctx->lcd_switch == MDSS_PANEL_ROSETTA)
		return 0;

	ret = mdss_diag_panel_switch_panel_page(pdata, 0xE0);
	if (!ret)
		ret = mdss_diag_panel_dcs_write1(pdata, 0xB0, 0x98);
	if (!ret)
		ret = mdss_diag_panel_switch_panel_page(pdata,
				MDSS_DIAG_DEFAULT_PAGE);

	return ret;
}

int mdss_diag_set_adjusted(struct mdss_panel_data *pdata)
{
	int ret;
	struct mdss_dsi_ctrl_pdata *ctrl_pdata;

	ctrl_pdata = container_of(pdata, struct mdss_dsi_ctrl_pdata, panel_data);

	mdss_diag_init_adjustable_params();

	ret = mdss_diag_set_flicker_if_adjusted(ctrl_pdata);
	if (ret)
		pr_err("%s: failed to set flicker. ret=%d\n", __func__, ret);

	ret = mdss_diag_set_panel_gmm(pdata);
	if (ret)
		pr_err("%s: failed to set gmm. ret=%d\n", __func__, ret);

	mdss_diag_panel_switch_panel_page(pdata, MDSS_DIAG_DEFAULT_PAGE);

	/* The panel on commands do not contain set_display_on */
	return mdss_diag_panel_dispon(pdata);
}
