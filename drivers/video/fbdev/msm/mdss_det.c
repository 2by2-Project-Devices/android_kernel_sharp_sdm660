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
#include <linux/errno.h>
#include <linux/fb.h>
#include <linux/platform_device.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/wakelock.h>
#include <linux/interrupt.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <soc/qcom/sh_smem.h>
#include "mdss_mdp.h"
#include "mdss_fb.h"
#include "mdss_dsi.h"
#include "msm_mdss_context.h"

#define DETIN_NAME	"detin"
#define MIPIERR_NAME	"mipierr"
#define DISPONCHK_NAME	"disponchk"

struct mdss_det_irq {
	bool enable;
	char *name;
	int irq;
	int gpio;
	int trigger;
	struct wake_lock wakelock;
	struct work_struct work;
	void (*workqueue_handler)(struct work_struct *work);
};

static struct {
	/* the interrupts are requested only when the panel is on */
	bool panel_on;
	int recovery_cnt;
	struct mdss_det_irq detin;
	struct mdss_det_irq mipierr;
	struct msm_fb_data_type *mfd;
	struct delayed_work delayedwk;
	struct wake_lock dispon_wakelock;
} mdss_det_ctx = {0};

static int mdss_det_irq_init
	(struct platform_device *pdev, struct mdss_det_irq *ptr);
static irqreturn_t mdss_det_isr(int irq_num, void *data);
static int mdss_det_set_irq(struct mdss_det_irq *ptr, bool enable);
static void mdss_det_resume(void);
static void mdss_det_suspend(void);
static void mdss_det_request_recovery(void);
static int mdss_det_power_mode_chk(struct mdss_dsi_ctrl_pdata *ctrl);
static void mdss_det_mipierr_workqueue_handler(struct work_struct *work);
static int mdss_det_mipierr_port_chk(void);
static void mdss_det_detin_workqueue_handler(struct work_struct *work);
static int mdss_det_detin_port_chk(void);
static void mdss_det_dispon_recovery_work(struct work_struct *work);
static int mdss_det_chk_panel_on(struct mdss_dsi_ctrl_pdata *ctrl);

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

	ret = mdss_det_chk_panel_on(NULL);
	pr_debug("%s:out. ret=%d\n", __func__, ret);

	return ret;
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

static void mdss_det_dispon_recovery(void)
{
	wake_lock(&mdss_det_ctx.dispon_wakelock);
	schedule_delayed_work(&mdss_det_ctx.delayedwk, msecs_to_jiffies(100));
}

static void mdss_det_dispon_recovery_work(struct work_struct *work)
{
	pr_debug("%s: in\n", __func__);
	mdss_det_request_recovery();
	wake_unlock(&mdss_det_ctx.dispon_wakelock);
}

static int mdss_det_chk_panel_on(struct mdss_dsi_ctrl_pdata *ctrl)
{
	int ret = 0;

	if (ctrl) {
		ret = mdss_det_power_mode_chk(ctrl);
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
			} else if (disp_on_status
					== MDSS_PANEL_DISPONCHK_STATERR) {
				ret = -EINVAL;
			} else {
				ret = 0;
			}
		}
	}

	if (mdss_det_detin_port_chk()) {
		pr_err("%s:det port is low.\n", __func__);
		ret = -EIO;
	}
	if (mdss_det_mipierr_port_chk()) {
		pr_err("%s:mipi error port is high.\n", __func__);
		ret = -EIO;
	}
	if (ret) {
		if (mdss_det_ctx.recovery_cnt >= 3) {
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

static void mdss_det_request_recovery(void)
{
	if (!mdss_det_ctx.mfd)
		return;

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
	if (ptr->gpio == -EPROBE_DEFER)
		return ptr->gpio;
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

	INIT_WORK(&ptr->work, ptr->workqueue_handler);
	wake_lock_init(&ptr->wakelock, WAKE_LOCK_SUSPEND, ptr->name);
	pr_debug("%s:gpio=%d irq=%d\n", __func__, ptr->gpio, ptr->irq);
	return 0;
}

static irqreturn_t mdss_det_isr(int irq_num, void *data)
{
	struct mdss_det_irq *ptr;

	pr_debug("%s: irq_num=%d data=0x%p\n", __func__, irq_num, data);
	disable_irq_nosync(irq_num);

	if (!data) {
		pr_err("invalid isr parameter.\n");
		goto exit;
	}
	ptr = (struct mdss_det_irq *)data;

	if (!mdss_det_ctx.panel_on) {
		pr_debug("display OFF, will be exited.\n");
		goto exit;
	}
	wake_lock(&ptr->wakelock);

	schedule_work(&ptr->work);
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
		free_irq(ptr->irq, ptr);
		cancel_work_sync(&ptr->work);
		wake_unlock(&ptr->wakelock);
	}
	return ret;
}

static void mdss_det_resume(void)
{
	pr_debug("%s: in\n", __func__);

	if (mdss_det_ctx.panel_on)
		return;

	mdss_det_ctx.panel_on = true;
	mdss_det_set_irq(&mdss_det_ctx.mipierr, true);
	mdss_det_set_irq(&mdss_det_ctx.detin, true);
}

static void mdss_det_suspend(void)
{
	pr_debug("%s: in\n", __func__);
	cancel_delayed_work_sync(&mdss_det_ctx.delayedwk);
	wake_unlock(&mdss_det_ctx.dispon_wakelock);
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
	} else if (ret == -EPROBE_DEFER) {
		return ret;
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

static void mdss_det_mipierr_workqueue_handler(struct work_struct *work)
{
	pr_debug("%s: in\n", __func__);

	if (mdss_det_mipierr_port_chk()) {
		pr_err("%s:mipi error port is high.\n", __func__);
		mdss_det_hayabusa_mipierr_clear(mdss_dsi_get_ctrl_by_index(0));
		mdss_det_request_recovery();
	} else {
		pr_debug("mipi error port is low.\n");
		enable_irq(mdss_det_ctx.mipierr.irq);
	}
	pr_debug("%s: out\n", __func__);
	wake_unlock(&mdss_det_ctx.mipierr.wakelock);
	return;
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
	} else if (ret == -EPROBE_DEFER) {
		return ret;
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

static void mdss_det_detin_workqueue_handler(struct work_struct *work)
{
	pr_debug("%s: in\n", __func__);

	if (mdss_det_detin_port_chk()) {
		pr_err("%s:det port is low.\n", __func__);
		mdss_det_request_recovery();
	} else {
		pr_debug("det port is high.\n");
		enable_irq(mdss_det_ctx.detin.irq);
	}
	pr_debug("%s: out\n", __func__);
	wake_unlock(&mdss_det_ctx.detin.wakelock);
	return;
}

static const struct of_device_id mdss_det_mipierr_dt_match[] = {
	{ .compatible = "sharp,panel_mipierr", },
	{}
};
static const struct of_device_id mdss_det_detin_dt_match[] = {
	{ .compatible = "sharp,panel_det", },
	{}
};

static struct platform_driver mdss_det_mipierr_driver = {
	.probe = mdss_det_mipierr_probe,
	.driver = {
		.name = "sharp,panel_mipierr",
		.suppress_bind_attrs = true,
		.of_match_table = mdss_det_mipierr_dt_match,
	},
};

static struct platform_driver mdss_det_detin_driver = {
	.probe = mdss_det_detin_probe,
	.driver = {
		.name = "sharp,panel_det",
		.suppress_bind_attrs = true,
		.of_match_table = mdss_det_detin_dt_match,
	},
};

static int __init mdss_det_driver_init(void)
{
	int ret;

	INIT_DELAYED_WORK(&mdss_det_ctx.delayedwk,
		mdss_det_dispon_recovery_work);
	wake_lock_init(&mdss_det_ctx.dispon_wakelock,
		WAKE_LOCK_SUSPEND, DISPONCHK_NAME);

	ret = platform_driver_register(&mdss_det_mipierr_driver);
	if (ret)
		return ret;

	return platform_driver_register(&mdss_det_detin_driver);
}

module_init(mdss_det_driver_init);
