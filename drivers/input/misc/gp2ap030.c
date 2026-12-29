/* drivers/input/misc/gp2ap030.c - GP2AP030*00F v1.0.2ambient light sensor and proximity sensor driver
 *
 * Copyright (C) 2012 Sharp Corporation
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

#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_gpio.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>
#include <soc/qcom/sh_smem.h>

#define LIGHT_SENSOR_NAME		"light_sensor"
#define PROXIMITY_SENSOR_NAME	"proximity_sensor"

/* Registers */
#define REG_ADR_00	0x00	// Read & Write
#define REG_ADR_01	0x01	// Read & Write
#define REG_ADR_02	0x02	// Read & Write
#define REG_ADR_03	0x03	// Read & Write
#define REG_ADR_08	0x08	// Read & Write
#define REG_ADR_0C	0x0C	// Read  Only
#define REG_NUM		0x0C	// Number of writable registers

// Reg. 00H
#define	OP_SHUTDOWN		0x00	// OP3:0
#define	OP_RUN			0x80	// OP3:1
#define	OP_CONTINUOUS	0x40	// OP2:1
#define	OP_PS_ALS		0x00	// OP01:00
#define	OP_ALS			0x10	// OP01:01
#define	OP_PS			0x20	// OP01:10
#define	OP_COUNT		0x30	// OP01:11
#define	INT_ALCLEAR		0x0C	// PROX:1 FLAG_P:1 FLAG_A:0
#define	INT_NOCLEAR		0x0E	// PROX:1 FLAG_P:1 FLAG_A:1

// Reg. 01H
#define	PRST_1			0x00	// PRST:00
#define	RES_A_14		0x20	// RES_A:100
#define	RES_A_16		0x18	// RES_A:011
#define	RANGE_A_0		0x00	// RANGE_A:000
#define	RANGE_A_16		0x04	// RANGE_A:100
#define	RANGE_A_64		0x06	// RANGE_A:110
#define	RANGE_A_128		0x07	// RANGE_A:111

// Reg. 02H
#define	INTTYPE_L		0x00	// INTTYPE:0
#define	RES_P_12		0x10	// RES_P:010

// Reg. 03H
#define	INTVAL_0		0x00	// INTVAL:00
#define	INTVAL_16		0xC0	// INTVAL:11
#define	IS_65			0x20	// IS:10
#define	PIN_INT_PS		0x08	// PIN:10
#define	PIN_DETECT		0x0C	// PIN:11
#define	FREQ_327_5		0x00	// FREQ:0

/* event code */
#define ABS_WAKE				( ABS_BRAKE )
#define ABS_CONTROL_REPORT		( ABS_THROTTLE )
#define ABS_LUX_REPORT			( ABS_MISC )
#define ABS_DISTANCE_REPORT		( ABS_DISTANCE )

#define PS_DISTANCE_AWAY		( 7 )

#define SENSOR_DEFAULT_DELAY	( 200 )			/* 200 ms */
#define SENSOR_MAX_DELAY		( 5000 )		/* 5000 ms */

#define SENSOR_REGL_OFF_DELAY	( 1  * 1000 )	/* 1 ms */
#define SENSOR_REGL_ON_DELAY	( 5  * 1000 )	/* 5 ms */
#define SENSOR_MODE_DELAY		( 35 * 1000 )	/* 35 ms */
#define SENSOR_ALS_RANGE_DELAY_MS		( 40 )		/* 40  ms */
#define SENSOR_PS_RANGE_DELAY_MS		( 100 )		/* 100 ms */
#define PS_WAKE_TIMEOUT_MS		( 1000 )

#define I2C_RETRY_COUNT			( 10 )
#define REG_ADR00_READ_COUNT	( 4 )			/* REG_ADR00 read count */

#define ADO_MAX					( 65535 )
#define ALPH_ADJ0_VAL			( 0x3F5C )
#define ALPH_ADJ1_VAL			( 0x0CAC )
#define BETA_ADJ0_VAL			( 0x3F5C )
#define BETA_ADJ1_VAL			( 0x0CAC )
#define GAMM_ADJ0_VAL			( 0x03 )
#define GAMM_ADJ1_VAL			( 0x03 )

#define SENSOR_ALS_SMEM_ALS_SHFT_LTD	( 0x1F )
#define SENSOR_ALS_SMEM_ALS_SHFT_OUT	( 0x10 )
#define SENSOR_PSALS_ROUND_SHFT			( 1000 )
#define SENSOR_PSALS_ROUND_ADD			( 5 )
#define SENSOR_PSALS_ROUND_DIV			( 10 )
#define SENSOR_ALS_DATA_ALS0_VAL		( 64 )
#define SENSOR_ALS_DATA_ALS1_VAL		( 60 )
#define SENSOR_ALS_UPTO_NEXT_RANGE		( 0xFF37 )
#define SENSOR_ALS_DOWN_NEXT_RANGE		( 0x2EE0 )
#define SENSOR_ALS_DOWN_ZERO_RANGE		( 0x0BB8 )
#define SENSOR_ALS_BIT_RES_SHFT_VAL		( 3 )
#define SENSOR_ALS_BIT_RES_MASK_VAL		( 0x38 )
#define SENSOR_ALS_RANGE_BIT_MASK_VAL	( 0x07 )
#define SENSOR_ALS_BIT_ADO_SHFT_VAL		( 15 )
#define SENSOR_ALS_BIT_ADO_SHFT_MAX		( 32 )
#define SENSOR_ALS_BIT_RNG_SHFT_VAL		( 4 )

#define PSALS_RECOVERY_DELAY			( 10 * 1000 )	/* 10 ms */
#define PSALS_RECOVERY_POLLING_DELAY	( 5000 )		/* 5000 ms */
#define RECOVERY_RETRY_COUNT			( 3 )

struct gp2ap_data {
	struct mutex			mutex;
	struct i2c_client		*client;
	struct regulator		*vdd;
	u8						regData[REG_NUM];
	struct work_struct		recovery_work;

	struct input_dev		*als_input_dev;
	struct delayed_work		als_work;
	bool					als_enabled;
	bool					als_enabled_prev;
	int						als_delay;
	int						als_delay_gap;
	u8						als_range_prev;
	ktime_t					als_time;

	struct input_dev		*ps_input_dev;
	struct delayed_work		ps_polling_work;
	bool					ps_enabled;
	bool					ps_enabled_prev;
	int						ps_gpio;
};

struct gp2ap_mode {
	u8		shutdown;
	u8		reg01;
	u8		reg03;
	u8		run;
	bool	threshold;
	bool	verify;
};

struct gp2ap_ado_tbl {
	int		range_high;
	long	param_a;
	long	param_b;
};

static const struct gp2ap_ado_tbl gp2ap_ado_tbl[] = {
	{     3,   222,     349},
	{    57,   168,     593},
	{   629,   205,   -2000},
	{  2421,   450, -155000},
	{ 65536,   250,  308000}
};

/* *****************************************************************************
		Common
***************************************************************************** */
static int gp2ap_read(struct gp2ap_data *data, u8 reg, u8 *buf, int len)
{
	struct i2c_client *client = data->client;
	struct i2c_msg msg[2] = {
		{
			.addr	= client->addr,
			.len	= 1,
			.buf	= &reg,
		}, {
			.addr	= client->addr,
			.flags	= I2C_M_RD,
			.len	= len,
			.buf	= buf,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));
	if (ret != ARRAY_SIZE(msg)) {
		dev_err(&client->dev, "failed to read 0x%02x. ret=%d\n", reg, ret);
		return ret < 0 ? ret : -EIO;
	}

	return 0;
}

static int gp2ap_write(struct gp2ap_data *data, u8 reg, u8 value)
{
	struct i2c_client *client = data->client;
	int ret, i;

	for (i = 0; i < I2C_RETRY_COUNT; i++) {
		ret = i2c_smbus_write_byte_data(client, reg, value);
		if (!ret) {
			data->regData[reg] = value;
			return 0;
		}
	}
	dev_err(&client->dev, "failed to write 0x%02x. ret=%d\n", reg, ret);

	return ret;
}

static int gp2ap_write_threshold(struct gp2ap_data *data)
{
	static const u8 defval[] = { 0x00, 0x00, 0xff, 0xff };
	sharp_smem_common_type *smem = sh_smem_get_common_address();
	u8 value[4];
	u16 low, high;
	int ret, i;

	if (smem) {
		low = smem->shdiag_proxadj[0];
		high = smem->shdiag_proxadj[1];
		if (low == 0 || low == 0xffff || high == 0 || high == 0xffff)
			low = high = 0xffff;

		value[0] = low & 0xff;
		value[1] = low >> 8;
		value[2] = high & 0xff;
		value[3] = high >> 8;
	} else {
		memcpy(value, defval, sizeof(value));
	}

	for (i = 0; i < ARRAY_SIZE(value); i++) {
		ret = gp2ap_write(data, REG_ADR_08 + i, value[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static int gp2ap_set_mode(struct gp2ap_data *data, const struct gp2ap_mode *mode)
{
	u8 value;
	int ret, i;

	for (i = 0; i < REG_ADR00_READ_COUNT; i++) {
		ret = gp2ap_write(data, REG_ADR_00, mode->shutdown);
		if (ret)
			return ret;
		ret = gp2ap_write(data, REG_ADR_01, mode->reg01);
		if (ret)
			return ret;
		ret = gp2ap_write(data, REG_ADR_02, INTTYPE_L | RES_P_12);
		if (ret)
			return ret;
		ret = gp2ap_write(data, REG_ADR_03, mode->reg03);
		if (ret)
			return ret;
		if (mode->threshold) {
			ret = gp2ap_write_threshold(data);
			if (ret)
				return ret;
		}
		ret = gp2ap_write(data, REG_ADR_00, mode->run);
		if (ret || !mode->verify)
			return ret;

		ret = gp2ap_read(data, REG_ADR_00, &value, sizeof(value));
		if (ret)
			return ret;
		if (value != OP_SHUTDOWN)
			return 0;
	}
	dev_err(&data->client->dev, "failed to set mode\n");

	return -EIO;
}

static int gp2ap_power_on(struct gp2ap_data *data)
{
	int ret;

	ret = regulator_enable(data->vdd);
	if (ret) {
		dev_err(&data->client->dev,
				"failed to enable regulator. ret=%d\n", ret);
		return ret;
	}
	usleep_range(SENSOR_REGL_ON_DELAY, SENSOR_REGL_ON_DELAY + 100);

	return 0;
}

static void gp2ap_power_off(struct gp2ap_data *data)
{
	int ret;

	gp2ap_write(data, REG_ADR_00, OP_RUN);
	usleep_range(SENSOR_REGL_OFF_DELAY, SENSOR_REGL_OFF_DELAY + 100);
	gp2ap_write(data, REG_ADR_00, OP_SHUTDOWN);

	ret = regulator_disable(data->vdd);
	if (ret)
		dev_err(&data->client->dev,
				"failed to disable regulator. ret=%d\n", ret);
	memset(data->regData, 0, sizeof(data->regData));
}

static bool gp2ap_is_alive(struct gp2ap_data *data)
{
	u8 value;

	return !gp2ap_read(data, REG_ADR_00, &value, sizeof(value)) &&
			(value & OP_RUN);
}

static bool gp2ap_check_recovery(struct gp2ap_data *data)
{
	if (gp2ap_is_alive(data))
		return false;

	dev_err(&data->client->dev, "sensor is down\n");
	schedule_work(&data->recovery_work);

	return true;
}

/* *****************************************************************************
		Light Sensor
***************************************************************************** */
static int als_on(struct gp2ap_data *data)
{
	struct gp2ap_mode mode;
	int ret;

	if (data->ps_enabled) {
		mode = (struct gp2ap_mode) {
			.shutdown	= OP_SHUTDOWN | INT_ALCLEAR,
			.reg01		= RES_A_14 | (data->regData[REG_ADR_01] & RANGE_A_128),
			.reg03		= INTVAL_16 | IS_65 | PIN_DETECT | FREQ_327_5,
			.run		= OP_RUN | OP_CONTINUOUS | OP_PS_ALS | INT_ALCLEAR,
		};
		ret = gp2ap_set_mode(data, &mode);
		if (ret)
			return ret;
		usleep_range(SENSOR_MODE_DELAY, SENSOR_MODE_DELAY + 100);
	} else {
		mode = (struct gp2ap_mode) {
			.shutdown	= OP_SHUTDOWN,
			.reg01		= PRST_1 | RES_A_16,
			.reg03		= INTVAL_0 | PIN_INT_PS,
			.run		= OP_RUN | OP_CONTINUOUS | OP_ALS,
			.verify		= true,
		};
		ret = gp2ap_power_on(data);
		if (ret)
			return ret;
		ret = gp2ap_set_mode(data, &mode);
		if (ret) {
			gp2ap_power_off(data);
			return ret;
		}
	}
	data->als_time = ktime_get();

	return 0;
}

static int als_off(struct gp2ap_data *data)
{
	struct gp2ap_mode mode;

	data->als_time = 0;

	if (!data->ps_enabled) {
		gp2ap_power_off(data);
		return 0;
	}

	mode = (struct gp2ap_mode) {
		.shutdown	= OP_SHUTDOWN | INT_ALCLEAR,
		.reg01		= PRST_1 | (data->regData[REG_ADR_01] & RANGE_A_128),
		.reg03		= INTVAL_16 | IS_65 | PIN_DETECT | FREQ_327_5,
		.run		= OP_RUN | OP_CONTINUOUS | OP_PS | INT_ALCLEAR,
		.verify		= true,
	};

	return gp2ap_set_mode(data, &mode);
}

static int als_set_enabled(struct gp2ap_data *data, bool enabled)
{
	int ret = 0;
	int i;

	if (enabled) {
		for (i = 0; i < RECOVERY_RETRY_COUNT; i++) {
			ret = als_on(data);
			if (!ret)
				break;
		}
	} else {
		cancel_delayed_work(&data->als_work);
		ret = als_off(data);
	}
	if (ret) {
		dev_err(&data->client->dev, "failed to turn %s als. ret=%d\n",
				enabled ? "on" : "off", ret);
		return ret;
	}

	data->als_enabled_prev = data->als_enabled;
	data->als_enabled = enabled;
	if (enabled)
		schedule_delayed_work(&data->als_work, 0);

	return 0;
}

static void als_wait_after_shift_range(struct gp2ap_data *data, u8 range0)
{
	s64 delay;

	data->als_delay_gap = 0;

	if (range0 != data->als_range_prev ||
		data->ps_enabled != data->ps_enabled_prev ||
		data->als_enabled != data->als_enabled_prev) {
		if (data->ps_enabled)
			delay = SENSOR_ALS_RANGE_DELAY_MS;
		else
			delay = SENSOR_PS_RANGE_DELAY_MS;
		if (data->als_time)
			delay -= ktime_ms_delta(ktime_get(), data->als_time);

		if (delay > 0) {
			usleep_range(delay * 1000, delay * 1000 + 100);
			data->als_delay_gap = delay;
		}

		data->als_range_prev = range0;
		data->als_enabled_prev = data->als_enabled;
		data->ps_enabled_prev = data->ps_enabled;
	}

	data->als_time = 0;
}

static bool als_is_smem_valid(sharp_smem_common_type *smem)
{
	int i;

	if (!smem)
		return false;

	if (!smem->sh_als_adj0[0] && !smem->sh_als_adj1[0] &&
		!smem->sh_als_shift[0] && !smem->sh_als_adj0[1] &&
		!smem->sh_als_adj1[1] && !smem->sh_als_shift[1])
		return false;

	for (i = 0; i < 2; i++) {
		if (smem->sh_als_shift[i] > SENSOR_ALS_SMEM_ALS_SHFT_LTD ||
			smem->sh_als_shift[i] == SENSOR_ALS_SMEM_ALS_SHFT_OUT)
			return false;
	}

	return true;
}

static int als_adjust_ado(u32 data_als0, u32 data_als1, bool high_ir, u8 res, u8 range0)
{
	sharp_smem_common_type *smem = sh_smem_get_common_address();
	u16 alph;
	u16 beta;
	u8 gamm;
	int ado0;
	int shift_tmp;
	u64 ado_tmp;

	if (als_is_smem_valid(smem)) {
		alph = smem->sh_als_adj0[high_ir];
		beta = smem->sh_als_adj1[high_ir];
		gamm = smem->sh_als_shift[high_ir];
	} else {
		alph = high_ir ? ALPH_ADJ1_VAL : ALPH_ADJ0_VAL;
		beta = high_ir ? BETA_ADJ1_VAL : BETA_ADJ0_VAL;
		gamm = high_ir ? GAMM_ADJ1_VAL : GAMM_ADJ0_VAL;
	}

	ado0 = (data_als0 * alph) - (data_als1 * beta);
	if (ado0 < 0)
		ado0 = 0;

	shift_tmp = gamm;
	if (shift_tmp > SENSOR_ALS_BIT_ADO_SHFT_VAL)
		shift_tmp = SENSOR_ALS_BIT_ADO_SHFT_MAX - shift_tmp;

	if (res < SENSOR_ALS_BIT_RES_SHFT_VAL)
		shift_tmp += res - SENSOR_ALS_BIT_RES_SHFT_VAL;
	else
		shift_tmp += (res - SENSOR_ALS_BIT_RES_SHFT_VAL) * 2;
	shift_tmp += range0 - SENSOR_ALS_BIT_RNG_SHFT_VAL - SENSOR_ALS_BIT_ADO_SHFT_VAL;

	if (shift_tmp < 0)
		ado_tmp = (u64)ado0 >> -shift_tmp;
	else
		ado_tmp = (u64)ado0 << shift_tmp;

	return min_t(u64, ado_tmp, ADO_MAX);
}

static int als_shift_range(struct gp2ap_data *data, u8 range_next)
{
	int ret;

	ret = gp2ap_write(data, REG_ADR_00, (data->regData[REG_ADR_00] & OP_COUNT) |
			OP_SHUTDOWN | OP_CONTINUOUS | INT_NOCLEAR);
	if (ret)
		return ret;
	ret = gp2ap_write(data, REG_ADR_01,
			(data->regData[REG_ADR_01] & ~RANGE_A_128) | range_next);
	if (ret)
		return ret;
	ret = gp2ap_write(data, REG_ADR_00, (data->regData[REG_ADR_00] & OP_COUNT) |
			OP_RUN | OP_CONTINUOUS);
	if (ret)
		return ret;
	data->als_time = ktime_get();

	return 0;
}

static int als_get_ado(struct gp2ap_data *data)
{
	const u32 ir_val = (SENSOR_ALS_DATA_ALS1_VAL * SENSOR_PSALS_ROUND_SHFT /
			SENSOR_ALS_DATA_ALS0_VAL + SENSOR_PSALS_ROUND_ADD) /
			SENSOR_PSALS_ROUND_DIV;
	u8 rdata[4];
	u8 range0;
	u8 range_next;
	u8 res;
	u32 data_als0;
	u32 data_als1;
	u32 ir = 0;
	int ado;
	int ret;

	ret = gp2ap_read(data, REG_ADR_01, rdata, 1);
	if (ret)
		return ret;
	range0 = rdata[0] & SENSOR_ALS_RANGE_BIT_MASK_VAL;
	res = (rdata[0] & SENSOR_ALS_BIT_RES_MASK_VAL) >> SENSOR_ALS_BIT_RES_SHFT_VAL;

	als_wait_after_shift_range(data, range0);

	ret = gp2ap_read(data, REG_ADR_0C, rdata, sizeof(rdata));
	if (ret)
		return ret;
	data_als0 = rdata[1] << 8 | rdata[0];
	data_als1 = rdata[3] << 8 | rdata[2];

	if (data_als0)
		ir = (data_als1 * SENSOR_PSALS_ROUND_SHFT / data_als0 +
				SENSOR_PSALS_ROUND_ADD) / SENSOR_PSALS_ROUND_DIV;

	ado = als_adjust_ado(data_als0, data_als1, ir > ir_val, res, range0);

	if (res > SENSOR_ALS_BIT_RES_SHFT_VAL)
		data_als0 <<= (res - SENSOR_ALS_BIT_RES_SHFT_VAL) * 2;

	range_next = range0;
	switch (range0) {
	case RANGE_A_0:
		if (data_als0 >= SENSOR_ALS_UPTO_NEXT_RANGE)
			range_next = RANGE_A_16;
		break;
	case RANGE_A_16:
		if (data_als0 >= SENSOR_ALS_UPTO_NEXT_RANGE)
			range_next = RANGE_A_64;
		else if (data_als0 <= SENSOR_ALS_DOWN_ZERO_RANGE)
			range_next = RANGE_A_0;
		break;
	default:
		if (data_als0 <= SENSOR_ALS_DOWN_NEXT_RANGE)
			range_next = RANGE_A_16;
		break;
	}
	if (range_next != range0) {
		ret = als_shift_range(data, range_next);
		if (ret)
			return ret;
	}

	return ado;
}

static int als_get_lux(struct gp2ap_data *data)
{
	int ado, i;

	ado = als_get_ado(data);
	if (ado <= 0)
		return ado;

	for (i = 0; i < ARRAY_SIZE(gp2ap_ado_tbl) - 1; i++) {
		if (ado < gp2ap_ado_tbl[i].range_high)
			break;
	}

	return (ado * gp2ap_ado_tbl[i].param_a + gp2ap_ado_tbl[i].param_b + 50) / 100;
}

static void als_data_polling(struct work_struct *work)
{
	struct gp2ap_data *data = container_of(to_delayed_work(work),
			struct gp2ap_data, als_work);
	int lux, delay;

	mutex_lock(&data->mutex);
	if (!data->als_enabled || gp2ap_check_recovery(data)) {
		mutex_unlock(&data->mutex);
		return;
	}
	lux = als_get_lux(data);
	delay = max(data->als_delay - data->als_delay_gap, 0);
	mutex_unlock(&data->mutex);

	if (lux >= 0) {
		input_report_abs(data->als_input_dev, ABS_LUX_REPORT, lux);
		input_sync(data->als_input_dev);
	}

	schedule_delayed_work(&data->als_work, msecs_to_jiffies(delay));
}

static ssize_t als_delay_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct gp2ap_data *data = input_get_drvdata(to_input_dev(dev));

	return scnprintf(buf, PAGE_SIZE, "%d", data->als_delay);
}

static ssize_t als_delay_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct gp2ap_data *data = input_get_drvdata(to_input_dev(dev));
	unsigned int delay;
	int ret;

	ret = kstrtouint(buf, 10, &delay);
	if (ret)
		return ret;
	if (delay > SENSOR_MAX_DELAY)
		return -EINVAL;

	mutex_lock(&data->mutex);
	if (data->als_enabled)
		mod_delayed_work(system_wq, &data->als_work, msecs_to_jiffies(delay));

	if (data->als_delay != delay) {
		data->als_delay = delay;
		input_report_abs(data->als_input_dev, ABS_CONTROL_REPORT,
				(data->als_enabled << 16) | delay);
	}
	mutex_unlock(&data->mutex);

	return count;
}
static DEVICE_ATTR(als_delay, 0664, als_delay_show, als_delay_store);

static ssize_t als_enable_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct gp2ap_data *data = input_get_drvdata(to_input_dev(dev));

	return scnprintf(buf, PAGE_SIZE, "%d", data->als_enabled);
}

static ssize_t als_enable_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct gp2ap_data *data = input_get_drvdata(to_input_dev(dev));
	bool enabled;
	int ret;

	ret = kstrtobool(buf, &enabled);
	if (ret)
		return ret;

	mutex_lock(&data->mutex);
	if (data->als_enabled != enabled)
		ret = als_set_enabled(data, enabled);
	if (!ret) {
		input_report_abs(data->als_input_dev, ABS_CONTROL_REPORT,
				(enabled << 16) | data->als_delay);
		if (enabled)
			input_report_abs(data->als_input_dev, ABS_LUX_REPORT, -1);
	}
	mutex_unlock(&data->mutex);

	return ret ? ret : count;
}
static DEVICE_ATTR(als_enable, 0664, als_enable_show, als_enable_store);

static struct attribute *als_attrs[] = {
	&dev_attr_als_delay.attr,
	&dev_attr_als_enable.attr,
	NULL
};
ATTRIBUTE_GROUPS(als);

/* *****************************************************************************
		Proximity Sensor
***************************************************************************** */
static int ps_get_distance(struct gp2ap_data *data)
{
	return gpio_get_value_cansleep(data->ps_gpio) ? PS_DISTANCE_AWAY : 0;
}

static int ps_on(struct gp2ap_data *data)
{
	struct gp2ap_mode mode = {
		.shutdown	= OP_SHUTDOWN,
		.reg03		= INTVAL_16 | PIN_DETECT | IS_65,
		.threshold	= true,
		.verify		= true,
	};
	int ret;

	if (data->als_enabled) {
		mode.reg01 = RES_A_14 | (data->regData[REG_ADR_01] & RANGE_A_128);
		mode.run = OP_RUN | OP_CONTINUOUS | OP_PS_ALS | INT_ALCLEAR;
		ret = gp2ap_set_mode(data, &mode);
		if (ret)
			return ret;
		data->als_time = ktime_get();
	} else {
		mode.reg01 = PRST_1;
		mode.run = OP_RUN | OP_CONTINUOUS | OP_PS;
		ret = gp2ap_power_on(data);
		if (ret)
			return ret;
		ret = gp2ap_set_mode(data, &mode);
		if (ret) {
			gp2ap_power_off(data);
			return ret;
		}
		data->als_time = 0;
	}
	usleep_range(SENSOR_MODE_DELAY, SENSOR_MODE_DELAY + 100);

	return 0;
}

static int ps_off(struct gp2ap_data *data)
{
	struct gp2ap_mode mode;

	data->als_time = 0;

	if (!data->als_enabled) {
		gp2ap_power_off(data);
		return 0;
	}

	mode = (struct gp2ap_mode) {
		.shutdown	= OP_SHUTDOWN,
		.reg01		= PRST_1 | RES_A_16 | (data->regData[REG_ADR_01] & RANGE_A_128),
		.reg03		= INTVAL_0 | PIN_INT_PS,
		.run		= OP_RUN | OP_CONTINUOUS | OP_ALS,
	};

	return gp2ap_set_mode(data, &mode);
}

static int ps_set_enabled(struct gp2ap_data *data, bool enabled)
{
	int ret = 0;
	int i;

	if (enabled) {
		for (i = 0; i < RECOVERY_RETRY_COUNT; i++) {
			ret = ps_on(data);
			if (!ret)
				break;
		}
	} else {
		cancel_delayed_work(&data->ps_polling_work);
		disable_irq_nosync(data->client->irq);
		ret = ps_off(data);
		if (ret)
			enable_irq(data->client->irq);
	}
	if (ret) {
		dev_err(&data->client->dev, "failed to turn %s ps. ret=%d\n",
				enabled ? "on" : "off", ret);
		return ret;
	}

	data->ps_enabled_prev = data->ps_enabled;
	data->ps_enabled = enabled;
	if (enabled) {
		enable_irq(data->client->irq);
		schedule_delayed_work(&data->ps_polling_work, 0);
	}

	return 0;
}

static irqreturn_t ps_irq_thread(int irq, void *dev_id)
{
	struct gp2ap_data *data = dev_id;

	pm_wakeup_event(&data->client->dev, PS_WAKE_TIMEOUT_MS);

	mutex_lock(&data->mutex);
	if (data->ps_enabled) {
		input_report_abs(data->ps_input_dev, ABS_DISTANCE_REPORT,
				ps_get_distance(data));
		input_sync(data->ps_input_dev);
	}
	mutex_unlock(&data->mutex);

	return IRQ_HANDLED;
}

static void ps_recovery_polling(struct work_struct *work)
{
	struct gp2ap_data *data = container_of(to_delayed_work(work),
			struct gp2ap_data, ps_polling_work);

	mutex_lock(&data->mutex);
	if (data->ps_enabled && !gp2ap_check_recovery(data))
		schedule_delayed_work(&data->ps_polling_work,
				msecs_to_jiffies(PSALS_RECOVERY_POLLING_DELAY));
	mutex_unlock(&data->mutex);
}

static ssize_t ps_enable_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct gp2ap_data *data = input_get_drvdata(to_input_dev(dev));

	return scnprintf(buf, PAGE_SIZE, "%d", data->ps_enabled);
}

static ssize_t ps_enable_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct gp2ap_data *data = input_get_drvdata(to_input_dev(dev));
	bool enabled;
	int ret;

	ret = kstrtobool(buf, &enabled);
	if (ret)
		return ret;

	mutex_lock(&data->mutex);
	if (data->ps_enabled == enabled)
		goto out;

	ret = ps_set_enabled(data, enabled);
	if (ret)
		goto out;

	input_report_abs(data->ps_input_dev, ABS_CONTROL_REPORT, enabled << 16);
	if (enabled) {
		input_report_abs(data->ps_input_dev, ABS_DISTANCE_REPORT, -1);
		input_report_abs(data->ps_input_dev, ABS_DISTANCE_REPORT,
				ps_get_distance(data));
		input_sync(data->ps_input_dev);
	}
out:
	mutex_unlock(&data->mutex);

	return ret ? ret : count;
}
static DEVICE_ATTR(ps_enable, 0664, ps_enable_show, ps_enable_store);

static struct attribute *ps_attrs[] = {
	&dev_attr_ps_enable.attr,
	NULL
};
ATTRIBUTE_GROUPS(ps);

/* *****************************************************************************
		GP2AP03000F
***************************************************************************** */
static void gp2ap_recovery(struct work_struct *work)
{
	struct gp2ap_data *data = container_of(work, struct gp2ap_data,
			recovery_work);
	bool als_enabled, ps_enabled;

	mutex_lock(&data->mutex);
	als_enabled = data->als_enabled;
	ps_enabled = data->ps_enabled;
	if ((!als_enabled && !ps_enabled) || gp2ap_is_alive(data)) {
		if (als_enabled)
			schedule_delayed_work(&data->als_work, 0);
		if (ps_enabled)
			schedule_delayed_work(&data->ps_polling_work, 0);
		mutex_unlock(&data->mutex);
		return;
	}

	if (als_enabled)
		cancel_delayed_work(&data->als_work);
	if (ps_enabled) {
		cancel_delayed_work(&data->ps_polling_work);
		disable_irq_nosync(data->client->irq);
	}
	data->als_enabled = false;
	data->ps_enabled = false;
	data->als_time = 0;
	gp2ap_power_off(data);
	usleep_range(PSALS_RECOVERY_DELAY, PSALS_RECOVERY_DELAY + 100);

	if (als_enabled)
		als_set_enabled(data, true);
	if (ps_enabled)
		ps_set_enabled(data, true);
	mutex_unlock(&data->mutex);
}

static struct input_dev *gp2ap_input_init(struct gp2ap_data *data,
		const char *name, unsigned int code, int max,
		const struct attribute_group **groups)
{
	struct input_dev *dev;
	int ret;

	/*
	 * Do not set the parent, as the user space expects the attributes to be
	 * in /sys/devices/virtual/input.
	 */
	dev = input_allocate_device();
	if (!dev)
		return ERR_PTR(-ENOMEM);

	input_set_abs_params(dev, code, 0, max, 0, 0);
	input_set_abs_params(dev, ABS_RUDDER, 0, 0x1, 0, 0);
	input_set_abs_params(dev, ABS_WAKE, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(dev, ABS_CONTROL_REPORT, 0, 0x1ffff, 0, 0);

	dev->name = name;
	dev->dev.groups = groups;
	input_set_drvdata(dev, data);

	ret = input_register_device(dev);
	if (ret) {
		input_free_device(dev);
		return ERR_PTR(ret);
	}

	return dev;
}

static int gp2ap_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct gp2ap_data *data;
	int ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->client = client;
	data->als_delay = SENSOR_DEFAULT_DELAY;
	mutex_init(&data->mutex);
	INIT_DELAYED_WORK(&data->als_work, als_data_polling);
	INIT_DELAYED_WORK(&data->ps_polling_work, ps_recovery_polling);
	INIT_WORK(&data->recovery_work, gp2ap_recovery);
	i2c_set_clientdata(client, data);

	data->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(data->vdd)) {
		ret = PTR_ERR(data->vdd);
		if (ret != -EPROBE_DEFER)
			dev_err(dev, "failed to get regulator. ret=%d\n", ret);
		return ret;
	}

	data->ps_gpio = of_get_named_gpio(dev->of_node, "qcom,prox-int-gpio", 0);
	if (data->ps_gpio < 0)
		return data->ps_gpio;
	ret = devm_gpio_request_one(dev, data->ps_gpio, GPIOF_IN, "prox_int");
	if (ret) {
		dev_err(dev, "failed to request gpio. ret=%d\n", ret);
		return ret;
	}

	client->irq = gpio_to_irq(data->ps_gpio);
	irq_set_status_flags(client->irq, IRQ_NOAUTOEN);
	ret = devm_request_threaded_irq(dev, client->irq, NULL, ps_irq_thread,
			IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
			"proximity_int", data);
	if (ret) {
		dev_err(dev, "failed to request irq. ret=%d\n", ret);
		return ret;
	}

	data->als_input_dev = gp2ap_input_init(data, LIGHT_SENSOR_NAME,
			ABS_LUX_REPORT, 0x7fffffff, als_groups);
	if (IS_ERR(data->als_input_dev)) {
		ret = PTR_ERR(data->als_input_dev);
		dev_err(dev, "failed to register light sensor. ret=%d\n", ret);
		return ret;
	}

	data->ps_input_dev = gp2ap_input_init(data, PROXIMITY_SENSOR_NAME,
			ABS_DISTANCE_REPORT, PS_DISTANCE_AWAY, ps_groups);
	if (IS_ERR(data->ps_input_dev)) {
		ret = PTR_ERR(data->ps_input_dev);
		dev_err(dev, "failed to register proximity sensor. ret=%d\n", ret);
		input_unregister_device(data->als_input_dev);
		cancel_delayed_work_sync(&data->als_work);
		return ret;
	}

	device_init_wakeup(dev, true);

	return 0;
}

static int __maybe_unused gp2ap_suspend(struct device *dev)
{
	struct gp2ap_data *data = dev_get_drvdata(dev);

	/* The recovery restarts the polling, so stop them in this order */
	cancel_work_sync(&data->recovery_work);
	cancel_delayed_work_sync(&data->als_work);
	cancel_delayed_work_sync(&data->ps_polling_work);
	cancel_work_sync(&data->recovery_work);

	if (data->ps_enabled)
		enable_irq_wake(data->client->irq);

	return 0;
}

static int __maybe_unused gp2ap_resume(struct device *dev)
{
	struct gp2ap_data *data = dev_get_drvdata(dev);

	if (data->ps_enabled) {
		disable_irq_wake(data->client->irq);
		schedule_delayed_work(&data->ps_polling_work, 0);
	}
	if (data->als_enabled)
		schedule_delayed_work(&data->als_work, 0);

	return 0;
}

static SIMPLE_DEV_PM_OPS(gp2ap_pm_ops, gp2ap_suspend, gp2ap_resume);

static const struct i2c_device_id gp2ap_device_id[] = {
	{ "gp2ap030", 0 },
	{ }
};

static const struct of_device_id gp2ap_match_table[] = {
	{ .compatible = "sharp,gp2ap030" },
	{ }
};

static struct i2c_driver gp2ap_i2c_driver = {
	.driver = {
		.name = "gp2ap030",
		.of_match_table = gp2ap_match_table,
		.pm = &gp2ap_pm_ops,
		.suppress_bind_attrs = true,
	},
	.probe		= gp2ap_probe,
	.id_table	= gp2ap_device_id,
};
builtin_i2c_driver(gp2ap_i2c_driver);

MODULE_AUTHOR( "SHARP" ) ;
MODULE_DESCRIPTION( "Optical Sensor driver for GP2AP030*00F" ) ;
MODULE_LICENSE( "GPL" ) ;
