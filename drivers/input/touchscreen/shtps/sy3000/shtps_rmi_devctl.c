/* drivers/input/touchscreen/shtps/sy3000/shtps_rmi_devctl.c
 *
 * Copyright (c) 2017, Sharp. All rights reserved.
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
#include <linux/module.h>
#include <linux/err.h>
#include <linux/gpio.h>
#include <linux/delay.h>
#include <linux/regulator/consumer.h>

#include <linux/input/shtps_dev.h>
#include "shtps_param_extern.h"
#include "shtps_rmi_devctl.h"
#include "shtps_log.h"

/* -----------------------------------------------------------------------------------
 */
#define SHTPS_HWRESET_TIME_US					1
#define SHTPS_HWRESET_AFTER_TIME_MS				1
#define SHTPS_HWRESET_WAIT_MS					290

#if defined(SHTPS_DYNAMIC_RESET_ESD_ENABLE)
static struct regulator *shtps_esd = NULL;
static struct regulator *shtps_esd_vddh = NULL;
static struct shtps_esd_regulator_info shtps_devctl_esd_regulator_info = {0};
static struct shtps_esd_regulator_info *shtps_devctl_esd_regulator_info_p = NULL;

SHTPS_PARAM_DEF( SHTPS_ESD_REGULATOR_RESET_SLEEPTIME, 	100  );
#endif /* SHTPS_DYNAMIC_RESET_ESD_ENABLE */

/* -----------------------------------------------------------------------------------
 */
static int msm_shtps_gpio_setup(int irq, int rst)
{
    int rc = 0;

#if 0
    rc = gpio_request(irq, "shtps_irq");
    if (rc) {
        pr_err("%s() request gpio failed (irq)\n", __func__);
        return rc;
    }
#endif

    rc = gpio_request(rst, "shtps_rst");
    if (rc) {
        pr_err("%s() request gpio failed (rst)\n", __func__);
        return rc;
    }

    return 0;
}

static void msm_shtps_gpio_teardown(int irq, int rst)
{
#if 0
    gpio_free(irq);
#endif
    gpio_free(rst);
}

/* -----------------------------------------------------------------------------------
 */
int shtps_device_setup(int irq, int rst)
{
	return msm_shtps_gpio_setup(irq, rst);
}

void shtps_device_teardown(int irq, int rst)
{
	msm_shtps_gpio_teardown(irq, rst);
}

void shtps_device_reset(int rst)
{
	gpio_set_value(rst, 0);
	mb();
	udelay(SHTPS_HWRESET_TIME_US);

	gpio_set_value(rst, 1);
	mdelay(SHTPS_HWRESET_AFTER_TIME_MS);
}

void shtps_device_sleep(struct device* dev)
{
	int ret = 0;
	int enabled = 0;
	struct regulator *reg;

	reg = devm_regulator_get(dev, SHTPS_VREG_ID_VDDH);
	if (IS_ERR(reg)) {
		pr_err("Unable to get %s regulator\n", SHTPS_VREG_ID_VDDH);
		return;
	}

	enabled = regulator_is_enabled(reg);
	if(enabled == 0){
		ret = regulator_enable(reg);
		enabled = regulator_is_enabled(reg);
	}

	if (enabled){
		ret = regulator_set_mode(reg, REGULATOR_MODE_IDLE);
		if (ret != 0) {
			pr_err("Unable to set mode. ret[%d]\n", ret);
		}
	}else{
//		WARN_ON(!enabled);
		SHTPS_LOG_ERR_PRINT("%s regulator is not enabled\n", SHTPS_VREG_ID_VDDH);
	}

	if(ret != 0) {
		pr_err("regulator_set_mode fail, ret=%d, mode=%d\n", ret, REGULATOR_MODE_IDLE);
	}

	regulator_put(reg);
}

void shtps_device_wakeup(struct device* dev)
{
	int ret = 0;
	int enabled = 0;
	struct regulator *reg;

	reg = devm_regulator_get(dev, SHTPS_VREG_ID_VDDH);
	if (IS_ERR(reg)) {
		pr_err("Unable to get %s regulator\n", SHTPS_VREG_ID_VDDH);
		return;
	}

	enabled = regulator_is_enabled(reg);
	if(enabled == 0){
		ret = regulator_enable(reg);
		enabled = regulator_is_enabled(reg);
	}

	if (enabled){
		ret = regulator_set_mode(reg, REGULATOR_MODE_NORMAL);
		if (ret != 0) {
			pr_err("Unable to set mode. ret[%d]\n", ret);
		}
	}else{
//		WARN_ON(!enabled);
		SHTPS_LOG_ERR_PRINT("%s regulator is not enabled\n", SHTPS_VREG_ID_VDDH);
	}

	if(ret != 0) {
		pr_err("regulator_set_mode fail, ret=%d, mode=%d\n", ret, REGULATOR_MODE_NORMAL);
	}

	regulator_put(reg);
}

#if defined(SHTPS_DYNAMIC_RESET_ESD_ENABLE)
void shtps_esd_regulator_reset(void)
{
	int ret;

	SHTPS_LOG_FUNC_CALL();

	if(shtps_esd == NULL || shtps_esd_vddh == NULL || shtps_devctl_esd_regulator_info_p == NULL){
		SHTPS_LOG_ERR_PRINT("shtps_esd_regulator_reset Err shtps_esd=%p shtps_esd_vddh=%p shtps_devctl_esd_regulator_info_p=%p\n", shtps_esd, shtps_esd_vddh, shtps_devctl_esd_regulator_info_p);
		return;
	}

	gpio_set_value(shtps_devctl_esd_regulator_info_p->rst_pin, 0);

	gpio_request(shtps_devctl_esd_regulator_info_p->tp_spi_mosi, "TP_SPI_MOSI");
	gpio_request(shtps_devctl_esd_regulator_info_p->tp_spi_miso, "TP_SPI_MISO");
	gpio_request(shtps_devctl_esd_regulator_info_p->tp_spi_cs_n, "TP_SPI_CS_N");
	gpio_request(shtps_devctl_esd_regulator_info_p->tp_spi_clk, "TP_SPI_CLK");

	SHTPS_LOG_DBG_PRINT("pinctrl_select_state(gpio)\n");
	pinctrl_select_state(shtps_devctl_esd_regulator_info_p->pinctrl, shtps_devctl_esd_regulator_info_p->esd_gpio);

	ret = regulator_is_enabled(shtps_esd_vddh);
	if(ret == 0){
		ret = regulator_enable(shtps_esd_vddh);
		if (ret){
			SHTPS_LOG_ERR_PRINT("regulator vddh enable check Err[%d]\n",ret);
		}
	}

	ret = regulator_is_enabled(shtps_esd);
	if(ret == 0){
		ret = regulator_enable(shtps_esd);
		if (ret){
			SHTPS_LOG_ERR_PRINT("regulator enable check Err[%d]\n",ret);
		}
	}

	SHTPS_LOG_DBG_PRINT("regulator_disable()\n");
	ret = regulator_disable(shtps_esd);
	if (ret){
		SHTPS_LOG_ERR_PRINT("regulator disable Err[%d]\n",ret);
	}
	ret = regulator_disable(shtps_esd_vddh);
	if (ret){
		SHTPS_LOG_ERR_PRINT("regulator vddh disable Err[%d]\n",ret);
	}

	SHTPS_LOG_DBG_PRINT("msleep(%d) for regulator\n", SHTPS_ESD_REGULATOR_RESET_SLEEPTIME);
	msleep(SHTPS_ESD_REGULATOR_RESET_SLEEPTIME);

	SHTPS_LOG_DBG_PRINT("regulator_enable()\n");
	ret = regulator_enable(shtps_esd_vddh);
	if (ret){
		SHTPS_LOG_ERR_PRINT("regulator vddh enable Err[%d]\n",ret);
	}
	ret = regulator_enable(shtps_esd);
	if (ret){
		SHTPS_LOG_ERR_PRINT("regulator enable Err[%d]\n",ret);
	}

	SHTPS_LOG_DBG_PRINT("pinctrl_select_state(spi)\n");
	pinctrl_select_state(shtps_devctl_esd_regulator_info_p->pinctrl, shtps_devctl_esd_regulator_info_p->esd_spi);

	gpio_free(shtps_devctl_esd_regulator_info_p->tp_spi_mosi);
	gpio_free(shtps_devctl_esd_regulator_info_p->tp_spi_miso);
	gpio_free(shtps_devctl_esd_regulator_info_p->tp_spi_cs_n);
	gpio_free(shtps_devctl_esd_regulator_info_p->tp_spi_clk);
}

void shtps_esd_regulator_get(void)
{
	SHTPS_LOG_FUNC_CALL();

	if(shtps_esd != NULL || shtps_esd_vddh != NULL || shtps_devctl_esd_regulator_info_p == NULL){
		SHTPS_LOG_ERR_PRINT("shtps_esd_regulator_get Err shtps_esd=%p shtps_esd_vddh=%p shtps_devctl_esd_regulator_info_p=%p\n", shtps_esd, shtps_esd_vddh, shtps_devctl_esd_regulator_info_p);
		return ;
	}

	shtps_esd = devm_regulator_get(shtps_devctl_esd_regulator_info_p->dev, SHTPS_VREG_ID_VBUS);

	if (IS_ERR(shtps_esd)) {
		SHTPS_LOG_ERR_PRINT("regulator_get Err\n");
		shtps_esd = NULL;
		return;
	}

	shtps_esd_vddh = devm_regulator_get(shtps_devctl_esd_regulator_info_p->dev, SHTPS_VREG_ID_VDDH);

	if (IS_ERR(shtps_esd_vddh)) {
		SHTPS_LOG_ERR_PRINT("regulator_get vddh Err\n");
		regulator_put(shtps_esd);
		shtps_esd = NULL;
		shtps_esd_vddh = NULL;
		return;
	}
}

void shtps_esd_regulator_put(void)
{
	SHTPS_LOG_FUNC_CALL();

	if(shtps_esd == NULL){
		SHTPS_LOG_ERR_PRINT("shtps_esd_regulator_put Err shtps_esd=%p\n", shtps_esd);
	}
	else{
		regulator_put(shtps_esd);
		shtps_esd = NULL;
	}

	if(shtps_esd_vddh == NULL){
		SHTPS_LOG_ERR_PRINT("shtps_esd_regulator_put vddh Err shtps_esd_vddh=%p\n", shtps_esd_vddh);
	}
	else{
		regulator_put(shtps_esd_vddh);
		shtps_esd_vddh = NULL;
	}
}

void shtps_esd_regulator_init(struct shtps_esd_regulator_info *esd_regulator_info)
{
	int ret;

	SHTPS_LOG_FUNC_CALL();

	if(shtps_esd || shtps_esd_vddh)
	{
		return ;
	}

	if( esd_regulator_info == NULL ||
		esd_regulator_info->dev == NULL ||
		IS_ERR_OR_NULL(esd_regulator_info->pinctrl) ||
		IS_ERR_OR_NULL(esd_regulator_info->esd_spi) ||
		IS_ERR_OR_NULL(esd_regulator_info->esd_gpio) )
	{
		SHTPS_LOG_ERR_PRINT("[shtps] esd_regulator_info param init error\n");
		return ;
	}
	memcpy(&shtps_devctl_esd_regulator_info, esd_regulator_info, sizeof(shtps_devctl_esd_regulator_info));
	shtps_devctl_esd_regulator_info_p = &shtps_devctl_esd_regulator_info;

	shtps_esd_vddh = devm_regulator_get(shtps_devctl_esd_regulator_info_p->dev, SHTPS_VREG_ID_VDDH);

	if (IS_ERR(shtps_esd_vddh)) {
		SHTPS_LOG_ERR_PRINT("[shtps]regulator_init vddh Err\n");
		shtps_esd_vddh = NULL;
		return;
	}

	ret = regulator_is_enabled(shtps_esd_vddh);
	if(ret == 0){
		ret = regulator_enable(shtps_esd_vddh);
		if (ret){
			SHTPS_LOG_ERR_PRINT("[shtps]regulator_enable vddh Err[%d]\n",ret);
		}
	}

	regulator_put(shtps_esd_vddh);
	shtps_esd_vddh = NULL;

	shtps_esd = devm_regulator_get(shtps_devctl_esd_regulator_info_p->dev, SHTPS_VREG_ID_VBUS);

	if (IS_ERR(shtps_esd)) {
		SHTPS_LOG_ERR_PRINT("[shtps]regulator_init Err\n");
		shtps_esd = NULL;
		return;
	}

	ret = regulator_is_enabled(shtps_esd);
	if(ret == 0){
		ret = regulator_enable(shtps_esd);
		if (ret){
			SHTPS_LOG_ERR_PRINT("[shtps]regulator_enable Err[%d]\n",ret);
		}
	}

	ret = regulator_set_mode(shtps_esd, REGULATOR_MODE_NORMAL);
	if (ret != 0) {
		SHTPS_LOG_ERR_PRINT("[shtps]regulator_set_mode Err[%d]\n",ret);
	}

	regulator_put(shtps_esd);
	shtps_esd = NULL;

	gpio_request(shtps_devctl_esd_regulator_info_p->tp_spi_mosi, "TP_SPI_MOSI");
	gpio_request(shtps_devctl_esd_regulator_info_p->tp_spi_miso, "TP_SPI_MISO");
	gpio_request(shtps_devctl_esd_regulator_info_p->tp_spi_cs_n, "TP_SPI_CS_N");
	gpio_request(shtps_devctl_esd_regulator_info_p->tp_spi_clk, "TP_SPI_CLK");

	SHTPS_LOG_DBG_PRINT("pinctrl_select_state(spi)\n");
	pinctrl_select_state(shtps_devctl_esd_regulator_info_p->pinctrl, shtps_devctl_esd_regulator_info_p->esd_spi);

	gpio_free(shtps_devctl_esd_regulator_info_p->tp_spi_mosi);
	gpio_free(shtps_devctl_esd_regulator_info_p->tp_spi_miso);
	gpio_free(shtps_devctl_esd_regulator_info_p->tp_spi_cs_n);
	gpio_free(shtps_devctl_esd_regulator_info_p->tp_spi_clk);


	gpio_request(shtps_devctl_esd_regulator_info_p->tp_int, "TP_INT");

	SHTPS_LOG_DBG_PRINT("pinctrl_select_state(tp_int)\n");
	pinctrl_select_state(shtps_devctl_esd_regulator_info_p->pinctrl, shtps_devctl_esd_regulator_info_p->int_active);

	gpio_free(shtps_devctl_esd_regulator_info_p->tp_int);
}

void shtps_esd_regulator_remove(void)
{
	int ret;

	SHTPS_LOG_FUNC_CALL();

	if(shtps_esd != NULL){
		ret = regulator_disable(shtps_esd);
		if (ret){
			SHTPS_LOG_ERR_PRINT("[shtps]regulator_disable Err[%d]\n",ret);
		}

		regulator_put(shtps_esd);
		shtps_esd = NULL;
	}

	if(shtps_esd_vddh != NULL){
		ret = regulator_disable(shtps_esd_vddh);
		if (ret){
			SHTPS_LOG_ERR_PRINT("[shtps]regulator_disable vddh Err[%d]\n",ret);
		}

		regulator_put(shtps_esd_vddh);
		shtps_esd_vddh = NULL;
	}
}
#endif /* SHTPS_DYNAMIC_RESET_ESD_ENABLE */

MODULE_DESCRIPTION("SHARP TOUCHPANEL DRIVER MODULE");
MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("SHARP CORPORATION");
MODULE_VERSION("1.00");
