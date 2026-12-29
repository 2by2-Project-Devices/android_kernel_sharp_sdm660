/* drivers/video/fbdev/msm/mdss_det.c  (Display Driver)
 *
 * Copyright (C) 2017 SHARP CORPORATION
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

#include <linux/types.h>
#include <linux/ctype.h>
#include <linux/fb.h>
#include <linux/errno.h>
#include <linux/sched.h>
#include <linux/fb.h>
#include <linux/platform_device.h>
#include <linux/device.h>
#include <linux/wakelock.h>
#include <linux/interrupt.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/iopoll.h>
#include <soc/qcom/sh_smem.h>
#include "mdss_mdp.h"
#include "mdss_fb.h"
#include "mdss_dsi.h"
#ifdef CONFIG_SHARP_SHTERM
#include "misc/shterm_k.h"
#endif /* CONFIG_SHARP_SHTERM */
#include "msm_mdss_context.h"

#define DETIN_NAME	"detin"
#define MIPIERR_NAME	"mipierr"
#define DISPONCHK_NAME	"disponchk"

#define DETIN_ERR_COUNT	5
#define DETIN_ERR_ARRAY	(DETIN_ERR_COUNT-1)
#define DETIN_ERR_TIME	10000

struct mdss_det_irq {
	bool enable;
	char *name;
	int irq;
	int gpio;
	int trigger;
	ktime_t err_time[DETIN_ERR_ARRAY];
	struct wake_lock wakelock;
	struct workqueue_struct *workque;
	struct work_struct work;
	void (*workqueue_handler)(struct work_struct *work);
};

static struct {
	bool panel_on;
	int recovery_cnt;
	bool retry_over;
	struct mdss_det_irq detin;
	struct mdss_det_irq mipierr;
	struct msm_fb_data_type *mfd;
	struct workqueue_struct *delayedwkq;
	struct delayed_work delayedwk;
	struct wake_lock dispon_wakelock;
} mdss_det_ctx = {0};

static int mdss_det_irq_init
	(struct platform_device *pdev, struct mdss_det_irq *ptr);
static void mdss_det_remove(void);
static irqreturn_t mdss_det_isr(int irq_num, void *data);
static int mdss_det_set_irq(struct mdss_det_irq *ptr, bool enable);
static void mdss_det_resume(void);
static void mdss_det_suspend(void);
static void mdss_det_request_recovery(void);
static int mdss_det_power_mode_chk(struct mdss_dsi_ctrl_pdata *ctrl);
static int mdss_det_mipierr_probe(struct platform_device *pdev);
static void mdss_det_mipierr_workqueue_handler(struct work_struct *work);
static int mdss_det_mipierr_port_chk(void);
static int mdss_det_detin_probe(struct platform_device *pdev);
static void mdss_det_detin_workqueue_handler(struct work_struct *work);
static int mdss_det_detin_port_chk(void);
static void mdss_det_dispon_recovery_work(struct work_struct *work);
static int mdss_det_chk_panel_on(struct mdss_dsi_ctrl_pdata *ctrl);
#ifdef CONFIG_SHARP_SHTERM
static void mdss_det_shterm_send_event(int event);
#endif /* CONFIG_SHARP_SHTERM */

int mdss_det_init(struct msm_fb_data_type *mfd)
{
	int ret = 0;

	if (!mfd) {
		pr_err("%s:mfd parameter error.", __func__);
		return -EPERM;
	}
	if (mdss_det_ctx.mfd) {
		pr_warn("%s:already initialized", __func__);
		return 0;
	}
	mdss_det_ctx.mfd = mfd;
	mdss_det_ctx.recovery_cnt = 0;
	mdss_det_ctx.retry_over = false;
	mdss_det_ctx.delayedwkq
		= create_singlethread_workqueue(DISPONCHK_NAME);
	INIT_DELAYED_WORK(&mdss_det_ctx.delayedwk,
		mdss_det_dispon_recovery_work);
	wake_lock_init(&mdss_det_ctx.dispon_wakelock,
		WAKE_LOCK_SUSPEND, DISPONCHK_NAME);

	ret = mdss_det_chk_panel_on(NULL);
	pr_debug("%s:out. ret=%d\n", __func__, ret);

	return ret;
}

int mdss_det_post_panel_on(struct mdss_panel_data *pdata)
{
	mdss_det_resume();
	return 0;
}

int mdss_det_disponchk(struct mdss_dsi_ctrl_pdata *ctrl)
{
	return mdss_det_chk_panel_on(ctrl);
}

int mdss_dsi_pre_panel_off(struct mdss_panel_data *pdata)
{
	mdss_det_suspend();
	return 0;
}

bool mdss_det_is_retry_over(void)
{
	bool flg = mdss_det_ctx.retry_over;

	mdss_det_ctx.retry_over = false;

	return (flg);
}

static int mdss_det_dispon_recovery(void)
{
	int ret = 0;
	pr_debug("%s: in\n", __func__);
	if (!mdss_det_ctx.delayedwkq) {
		pr_err("%s:failed to create_singlethread_workqueue().\n",
			__func__);
		return -EFAULT;
	}
	wake_lock(&mdss_det_ctx.dispon_wakelock);

	ret = queue_delayed_work(
		mdss_det_ctx.delayedwkq,
		&mdss_det_ctx.delayedwk,
		msecs_to_jiffies(100));
	if (ret == 0) {
		wake_unlock(&mdss_det_ctx.dispon_wakelock);
		pr_err("%s:failed to queue_work(). ret=%d\n", __func__, ret);
	}
	pr_debug("%s: out ret=%d\n", __func__, ret);
	return 0;
}

static void mdss_det_dispon_recovery_work(struct work_struct *work)
{
	pr_debug("%s: in\n", __func__);
	mdss_det_request_recovery();
	wake_unlock(&mdss_det_ctx.dispon_wakelock);
}

#ifdef CONFIG_SHARP_SHTERM
static void mdss_det_shterm_send_event(int event)
{
	shbattlog_info_t info;
	memset(&info, 0, sizeof(info));

	info.event_num = event;
	shterm_k_set_event(&info);
}
#endif /* CONFIG_SHARP_SHTERM */

static int mdss_det_chk_panel_on(struct mdss_dsi_ctrl_pdata *ctrl)
{
	int ret = 0;
	struct mdss_data_type *mdata;

	if (ctrl) {
		mdata = mdss_mdp_get_mdata();
		if (!mdata) {
			pr_err("%s:failed to get mdata.\n", __func__);
			return -EFAULT;
		}
		ret = mdss_det_power_mode_chk(ctrl);
		if (ret) {
#ifdef CONFIG_SHARP_SHTERM
			if (ret == -EINVAL) {
				mdss_det_shterm_send_event(SHBATTLOG_EVENT_DISP_ESD_DISPOFF);
			} else if (ret == -EIO) {
				mdss_det_shterm_send_event(SHBATTLOG_EVENT_DISP_ESD_READ_ERROR);
			}
#endif /* CONFIG_SHARP_SHTERM */
		}
	} else {
		struct shdisp_boot_context *shdisp_boot_ctx = NULL;
		sharp_smem_common_type *smem = sh_smem_get_common_address();
		if (smem == NULL) {
			ret = 0;
			pr_err("%s: failed to "
				"sh_smem_get_common_address()\n",__func__);
		} else {
			unsigned char disp_on_status;
			shdisp_boot_ctx= (struct shdisp_boot_context*)
							smem->shdisp_data_buf;
			disp_on_status = shdisp_boot_ctx->disp_on_status;
			pr_info("%s: disp_on_status(from XBL)=%d\n",
				__func__, disp_on_status);
			if (disp_on_status == MDSS_PANEL_DISPONCHK_READERR) {
				ret = -EIO;
#ifdef CONFIG_SHARP_SHTERM
				mdss_det_shterm_send_event(
					SHBATTLOG_EVENT_DISP_ESD_READ_ERROR);
#endif /* CONFIG_SHARP_SHTERM */
			} else if (disp_on_status
					== MDSS_PANEL_DISPONCHK_STATERR) {
				ret = -EINVAL;
#ifdef CONFIG_SHARP_SHTERM
				mdss_det_shterm_send_event(
					SHBATTLOG_EVENT_DISP_ESD_DISPOFF);
#endif /* CONFIG_SHARP_SHTERM */
			} else {
				ret = 0;
			}
		}
	}

	if (mdss_det_detin_port_chk()) {
#ifdef CONFIG_SHARP_SHTERM
		mdss_det_shterm_send_event(SHBATTLOG_EVENT_DISP_ESD_SLPIN);
#endif /* CONFIG_SHARP_SHTERM */
		pr_err("%s:det port is low.\n", __func__);
		ret = -EIO;
	}
	if (mdss_det_mipierr_port_chk()) {
#ifdef CONFIG_SHARP_SHTERM
		mdss_det_shterm_send_event(SHBATTLOG_EVENT_DISP_ESD_MIPI_ERROR);
#endif /* CONFIG_SHARP_SHTERM */
		pr_err("%s:mipi error port is high.\n", __func__);
		ret = -EIO;
	}
	if (ret) {
		if (mdss_det_ctx.recovery_cnt >= 3) {
			if (mdata->lcd_switch == MDSS_PANEL_ROSETTA) {
				mdss_det_ctx.retry_over = true;
				mdss_det_dispon_recovery();
			} else {
				pr_debug("%s: retry_over flag not set\n",
							__func__);
			}
			pr_err("%s:recovery retry over. recovery_cnt=%d\n",
				__func__, mdss_det_ctx.recovery_cnt);
		} else {
			mdss_det_dispon_recovery();
		}
		mdss_det_ctx.recovery_cnt++;
	} else {
		mdss_det_ctx.recovery_cnt = 0;
	}
	pr_debug("%s:out. ret=%d\n", __func__, ret);

	mdss_det_resume();
	return ret;
}

static int mdss_det_power_mode_chk(struct mdss_dsi_ctrl_pdata *ctrl)
{
	int ret = 0;
	int rc = 0;
	struct dcs_cmd_req cmdreq;
	unsigned char rbuf[2] = {0x00, 0x00};
	char read_cmd[] = {0x0a};
	struct dsi_cmd_desc dcs_read_cmd = {
		{DTYPE_DCS_READ, 1, 0, 1, 5, sizeof(read_cmd)},
		read_cmd
	};
	memset(&cmdreq, 0, sizeof(cmdreq));
	cmdreq.cmds = &dcs_read_cmd;
	cmdreq.cmds_cnt = 1;
	cmdreq.flags = CMD_REQ_RX | CMD_REQ_COMMIT;
	cmdreq.rlen = 1;
	cmdreq.rbuf = rbuf;
	cmdreq.cb = NULL; /* call back */

	ret = mdss_dsi_cmdlist_put(ctrl, &cmdreq);
	pr_debug("%s: ret=%d, rbuf=0x%02X\n", __func__, ret, rbuf[0]);
	if (ret != 1) {
		pr_err("%s: failed to dcs read. rbuf[0x%02X], ret[%d]\n",
			__func__, rbuf[0], ret);
		rc = -EIO;
	}
	if (rbuf[0] != 0x9C) {
		pr_err("%s: disp on chk ng. rbuf[0x%02X]\n",
			__func__, rbuf[0]);
		rc = -EINVAL;
	}
	return rc;
}

static void mdss_det_remove(void)
{
	memset(&mdss_det_ctx, 0x00, sizeof(mdss_det_ctx));

	pr_debug("%s: out\n", __func__);
}

static void mdss_det_request_recovery(void)
{
	mdss_fb_report_panel_dead(mdss_det_ctx.mfd);
	pr_warn("%s: recovery_cnt=%d\n", __func__, mdss_det_ctx.recovery_cnt);
}

static int mdss_det_irq_init(struct platform_device *pdev, struct mdss_det_irq *ptr)
{
	struct resource *pr = NULL;

	if (!pdev || !ptr) {
		pr_err("%s:parameter error.", __func__);
		return -EPERM;
	}
	ptr->gpio = of_get_named_gpio(pdev->dev.of_node, ptr->name, 0);
	if (!gpio_is_valid(ptr->gpio)) {
		pr_err("%s:failed to get named gpio().\n", ptr->name);
		return -EFAULT;
	}
	pr = platform_get_resource_byname(pdev, IORESOURCE_IRQ, ptr->name);
	if (pr != NULL) {
		ptr->irq = pr->start;
	} else if (0 <= gpio_to_irq(ptr->gpio)) {
		ptr->irq = gpio_to_irq(ptr->gpio);
	} else {
		pr_err("%s:failed to get irq().\n", ptr->name);
		return -EFAULT;
	}

	ptr->workque = create_singlethread_workqueue(ptr->name);
	if (!ptr->workque) {
		pr_err("%s:failed to create_singlethread_workqueue().\n", ptr->name);
		return -EFAULT;
	}
	if (!ptr->workqueue_handler) {
		pr_err("%s:workqueue_handler parameter error.\n", ptr->name);
		return -EPERM;
	}
	INIT_WORK(&ptr->work, ptr->workqueue_handler);
	wake_lock_init(&ptr->wakelock, WAKE_LOCK_SUSPEND, ptr->name);
	pr_debug("%s:gpio=%d irq=%d\n", __func__, ptr->gpio, ptr->irq);
	memset(ptr->err_time, 0, sizeof(ptr->err_time));
	return 0;
}

static irqreturn_t mdss_det_isr(int irq_num, void *data)
{
	int ret;
	struct mdss_det_irq *ptr;

	pr_debug("%s: irq_num=%d data=0x%p\n", __func__, irq_num, data);
	disable_irq_nosync(irq_num);

	if (!data) {
		pr_err("invalid isr parameter.\n");
		goto exit;
	}
	ptr = (struct mdss_det_irq *)data;

	if (!ptr->workque) {
		pr_err("invalid work queue.\n");
		goto exit;
	}
	if (!mdss_det_ctx.panel_on) {
		pr_debug("display OFF, will be exited.\n");
		goto exit;
	}
	wake_lock(&ptr->wakelock);

	ret = queue_work(ptr->workque, &ptr->work);
	if (ret == 0) {
		wake_unlock(&ptr->wakelock);
		pr_err("%s:failed to queue_work(). ret=%d\n",
			__func__, ret);
	}
	pr_debug("%s: out\n", __func__);
exit:
	return IRQ_HANDLED;
}

static int mdss_det_set_irq(struct mdss_det_irq *ptr, bool enable)
{
	int ret = 0;

	pr_debug("%s: data=0x%p, enable=%d\n", __func__, ptr, enable);
	if (ptr == NULL) {
		pr_err("%s:parameter error.\n", __func__);
		return -EPERM;
	}
	if (!ptr->enable) {
		pr_debug("%s:not irq configuration.\n", __func__);
		return -ENODEV;
	}
	if (enable) {
		ret = request_irq(ptr->irq, mdss_det_isr,
					ptr->trigger, ptr->name, ptr);
		if (ret) {
			pr_err("%s:failed to request_irq().(ret=%d)\n"
				, ptr->name, ret);
		}
	} else {
		disable_irq(ptr->irq);
		free_irq(ptr->irq, ptr);
	}
	return ret;
}

static void mdss_det_resume(void)
{
	pr_debug("%s: in\n", __func__);

	mdss_det_ctx.panel_on = true;
	mdss_det_set_irq(&mdss_det_ctx.mipierr, true);
	mdss_det_set_irq(&mdss_det_ctx.detin, true);
}

static void mdss_det_suspend(void)
{
	pr_debug("%s: in\n", __func__);
	cancel_delayed_work_sync(&mdss_det_ctx.delayedwk);
	if (mdss_det_ctx.panel_on) {
		mdss_det_ctx.panel_on = false;
		mdss_det_set_irq(&mdss_det_ctx.detin, false);
		mdss_det_set_irq(&mdss_det_ctx.mipierr, false);
	}
}

static int mdss_det_mipierr_probe(struct platform_device *pdev)
{
	int ret = 0;

	pr_debug("%s: in\n", __func__);
	if (pdev == NULL) {
		pr_err("%s:pdev parameter error.\n", __func__);
		return -EPERM;
	}
	mdss_det_ctx.mipierr.name = MIPIERR_NAME;
	mdss_det_ctx.mipierr.trigger = IRQF_TRIGGER_HIGH;
	mdss_det_ctx.mipierr.workqueue_handler
		= mdss_det_mipierr_workqueue_handler;
	ret = mdss_det_irq_init(pdev, &mdss_det_ctx.mipierr);
	if (!ret) {
		mdss_det_ctx.mipierr.enable = true;
	} else {
		pr_warn("%s:mipi_err port no config.\n", __func__);
		mdss_det_ctx.mipierr.enable = false;
	}
	pr_debug("%s: out\n", __func__);
	return 0;
}

static int mdss_det_mipierr_port_chk(void)
{
	if (!mdss_det_ctx.mipierr.enable) {
		pr_debug("%s:not gpio configuration.\n", __func__);
		return 0;
	}
	if (gpio_get_value(mdss_det_ctx.mipierr.gpio)) {
		return -EIO;
	}
	return 0;
}

static int mdss_det_dsi_cmd_bta_sw_trigger(struct mdss_dsi_ctrl_pdata *ctrl)
{
	u32 status;
	int timeout_us = 35000;
	u32 ack = 0x10000000;

	pr_debug("%s: in\n", __func__);

	if (ctrl == NULL) {
		pr_err("%s: ctrl is NULL.\n", __func__);
		return -EINVAL;
	}

	/* CMD_MODE_BTA_SW_TRIGGER */
	MIPI_OUTP((ctrl->ctrl_base) + 0x098, 0x01);	/* trigger */
	wmb();

	/* Check for CMD_MODE_DMA_BUSY */
	if (readl_poll_timeout(((ctrl->ctrl_base) + 0x0008),
				status, ((status & 0x0010) == 0),
				0, timeout_us)) {
		pr_info("%s: timeout. status=0x%08x\n", __func__, status);
		return -EIO;
	}

	/* DSI_ACK_ERR_STATUS */
	status = MIPI_INP((ctrl->ctrl_base) + 0x0068);
	if (status) {
		MIPI_OUTP((ctrl->ctrl_base) + 0x0068, status);
		/* Writing of an extra 0 needed to clear error bits */
		MIPI_OUTP((ctrl->ctrl_base) + 0x0068, 0);

		status &= ~(ack);
		if(status){
			pr_err("%s: status=0x%08x\n", __func__, status);
			return -EIO;
		}
	}

	pr_debug("%s: out status=0x%08x\n", __func__, status);

	return 0;
}

static int mdss_det_rosetta_mipierr_clear(struct mdss_dsi_ctrl_pdata *ctrl)
{
	int ret = 0;
	struct mdss_dsi_ctrl_pdata *sctrl = NULL;
	sctrl = mdss_dsi_get_other_ctrl(ctrl);
	pr_debug("%s: in\n", __func__);

	mdss_dsi_clk_ctrl(ctrl, ctrl->dsi_clk_handle,
			MDSS_DSI_ALL_CLKS, MDSS_DSI_CLK_ON);
	if (sctrl) {
		mdss_dsi_clk_ctrl(sctrl, sctrl->dsi_clk_handle,
				MDSS_DSI_ALL_CLKS, MDSS_DSI_CLK_ON);
	}

	mdss_det_dsi_cmd_bta_sw_trigger(ctrl);
	if (sctrl) {
		mdss_det_dsi_cmd_bta_sw_trigger(sctrl);
	}

	mdss_dsi_clk_ctrl(ctrl, ctrl->dsi_clk_handle,
		MDSS_DSI_ALL_CLKS, MDSS_DSI_CLK_OFF);
	if (sctrl) {
		mdss_dsi_clk_ctrl(sctrl, sctrl->dsi_clk_handle,
				MDSS_DSI_ALL_CLKS, MDSS_DSI_CLK_OFF);
	}

	pr_debug("%s:end ret=%d\n", __func__, ret);
	return 0;
}

static int mdss_det_hayabusa_mipierr_clear(struct mdss_dsi_ctrl_pdata *ctrl)
{
	int ret = 0;
	struct dcs_cmd_req cmdreq;
	unsigned char addr_value[][2] = {
		{0xFF, 0x10},
		{0xAD, 0x00},
	};

	struct dsi_cmd_desc clear_cmd[] = {
		{{DTYPE_DCS_WRITE1, 1, 0, 0, 1, 2}, addr_value[0]},
		{{DTYPE_DCS_WRITE1, 1, 0, 0, 1, 2}, addr_value[1]},
	};

	pr_debug("%s: in\n", __func__);
	if (!ctrl) {
		pr_err("%s:ctl parameter error.\n", __func__);
		return -EPERM;
	}
	memset(&cmdreq, 0, sizeof(cmdreq));
	cmdreq.cmds = clear_cmd;
	cmdreq.cmds_cnt = ARRAY_SIZE(clear_cmd);
	cmdreq.flags = CMD_REQ_COMMIT | CMD_CLK_CTRL;
	cmdreq.rlen = 0;
	cmdreq.cb = NULL;
	ret = mdss_dsi_cmdlist_put(ctrl, &cmdreq);

	pr_debug("%s:end ret=%d\n", __func__, ret);
	if (ret > 0) {
		ret = 0;
	}
	return ret;
}

static int mdss_det_mipierr_clear(struct mdss_dsi_ctrl_pdata *ctrl)
{
	int ret = 0;
	struct mdss_data_type *mdata;

	mdata = mdss_mdp_get_mdata();
	if (!mdata) {
		pr_err("%s:failed to get mdata.\n", __func__);
		return -EFAULT;
	}
	if (mdata->lcd_switch == MDSS_PANEL_ROSETTA) {
		ret = mdss_det_rosetta_mipierr_clear(ctrl);
	} else {
		ret = mdss_det_hayabusa_mipierr_clear(ctrl);
	}
	return ret;
}

static void mdss_det_mipierr_workqueue_handler(struct work_struct *work)
{
	pr_debug("%s: in\n", __func__);

	if (mdss_det_mipierr_port_chk()) {
		pr_err("%s:mipi error port is high.\n", __func__);
#ifdef CONFIG_SHARP_SHTERM
		mdss_det_shterm_send_event(SHBATTLOG_EVENT_DISP_ESD_MIPI_ERROR);
#endif /* CONFIG_SHARP_SHTERM */
		mdss_det_mipierr_clear(mdss_dsi_get_ctrl_by_index(0));
		mdss_det_request_recovery();
	} else {
		pr_debug("mipi error port is low.\n");
		enable_irq(mdss_det_ctx.mipierr.irq);
	}
	pr_debug("%s: out\n", __func__);
	wake_unlock(&mdss_det_ctx.mipierr.wakelock);
	return;
}

static int mdss_det_mipierr_remove(struct platform_device *pdev)
{
	pr_debug("%s: in\n", __func__);
	return 0;
}

static int mdss_det_detin_probe(struct platform_device *pdev)
{
	int ret = 0;

	pr_debug("%s: in\n", __func__);
	if (pdev == NULL) {
		pr_err("%s:pdev parameter error.\n", __func__);
		return -EPERM;
	}
	mdss_det_ctx.detin.name = DETIN_NAME;
	mdss_det_ctx.detin.trigger = IRQF_TRIGGER_FALLING;
	mdss_det_ctx.detin.workqueue_handler
		= mdss_det_detin_workqueue_handler;
	ret = mdss_det_irq_init(pdev, &mdss_det_ctx.detin);
	if (!ret) {
		mdss_det_ctx.detin.enable = true;
	} else {
		pr_warn("%s:detin port no config.\n", __func__);
		mdss_det_ctx.detin.enable = false;
	}
	pr_debug("%s: out\n", __func__);
	return 0;
}

static int mdss_det_detin_port_chk(void)
{
	if (!mdss_det_ctx.detin.enable) {
		pr_debug("%s:not gpio configuration.\n", __func__);
		return 0;
	}
	if (!gpio_get_value(mdss_det_ctx.detin.gpio)) {
		return -EIO;
	}
	return 0;
}

static void mdss_det_detin_set_time(ktime_t cur_time) {
	int i = 0;

	for (i=(DETIN_ERR_ARRAY-1); i>0; i--) {
		mdss_det_ctx.detin.err_time[i] =
				mdss_det_ctx.detin.err_time[i-1];
	}

	mdss_det_ctx.detin.err_time[0] = cur_time;
}

static void mdss_det_detin_chk_cnt(void)
{
	ktime_t cur_time;
	s64 diff_ms;

	cur_time = ktime_get_boottime();
	if (mdss_det_ctx.detin.err_time[DETIN_ERR_ARRAY-1].tv64 != 0) {
		diff_ms = ktime_ms_delta(cur_time,
			mdss_det_ctx.detin.err_time[DETIN_ERR_ARRAY-1]);
		if (diff_ms <= DETIN_ERR_TIME) {
			goto error;
		}
	}

	mdss_det_detin_set_time(cur_time);
	return;

error:
	mdss_det_ctx.retry_over = true;
	memset(mdss_det_ctx.detin.err_time, 0,
					sizeof(mdss_det_ctx.detin.err_time));
	return;
}

static void mdss_det_detin_workqueue_handler(struct work_struct *work)
{
	struct mdss_data_type *mdata;

	pr_debug("%s: in\n", __func__);

	if (mdss_det_detin_port_chk()) {
		pr_err("%s:det port is low.\n", __func__);
#ifdef CONFIG_SHARP_SHTERM
		mdss_det_shterm_send_event(SHBATTLOG_EVENT_DISP_ESD_DRVOFF);
#endif /* CONFIG_SHARP_SHTERM */
		mdata = mdss_mdp_get_mdata();
		if (mdata) {
			if (mdata->lcd_switch == MDSS_PANEL_ROSETTA) {
				mdss_det_detin_chk_cnt();
			} else {
				pr_debug("%s: retry_over flag not set\n", __func__);
			}
		} else {
			pr_err("%s:failed to get mdata.\n", __func__);
		}
		mdss_det_request_recovery();
	} else {
		pr_debug("det port is high.\n");
		enable_irq(mdss_det_ctx.detin.irq);
	}
	pr_debug("%s: out\n", __func__);
	wake_unlock(&mdss_det_ctx.detin.wakelock);
	return;
}

static int mdss_det_detin_remove(struct platform_device *pdev)
{
	pr_debug("%s: in\n", __func__);
	return 0;
}

#ifdef CONFIG_OF
static const struct of_device_id mdss_det_mipierr_dt_match[] = {
	{ .compatible = "sharp,panel_mipierr", },
	{}
};
static const struct of_device_id mdss_det_detin_dt_match[] = {
	{ .compatible = "sharp,panel_det", },
	{}
};
#else
#define mdss_det_mipierr_dt_match NULL;
#define mdss_det_detin_dt_match NULL;
#endif /* CONFIG_OF */

static struct platform_driver mdss_det_mipierr_driver = {
	.probe = mdss_det_mipierr_probe,
	.remove = mdss_det_mipierr_remove,
	.shutdown = NULL,
	.driver = {
		/*
		 * Driver name must match the device name added in
		 * platform.c.
		 */
		.name = "sharp,panel_mipierr",
		.of_match_table = mdss_det_mipierr_dt_match,
	},
};

static struct platform_driver mdss_det_detin_driver = {
	.probe = mdss_det_detin_probe,
	.remove = mdss_det_detin_remove,
	.shutdown = NULL,
	.driver = {
		/*
		 * Driver name must match the device name added in
		 * platform.c.
		 */
		.name = "sharp,panel_det",
		.of_match_table = mdss_det_detin_dt_match,
	},
};

static int mdss_det_register_driver(void)
{
	int ret = 0;
	ret = platform_driver_register(&mdss_det_mipierr_driver);
	if (!ret)
		ret = platform_driver_register(&mdss_det_detin_driver);
	return ret;
}

static int __init mdss_det_driver_init(void)
{
	int ret;

	pr_debug("%s: in\n", __func__);
	ret = mdss_det_register_driver();
	if (ret) {
		pr_err("det_register_driver() failed!\n");
		return ret;
	}
	return 0;
}

static void __exit mdss_det_driver_exit(void)
{
	pr_debug("%s: in\n", __func__);
	mdss_det_remove();
	platform_driver_unregister(&mdss_det_mipierr_driver);
	platform_driver_unregister(&mdss_det_detin_driver);
}

module_init(mdss_det_driver_init);
module_exit(mdss_det_driver_exit);
