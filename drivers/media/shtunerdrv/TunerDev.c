/**************************************************************************************************/
/** 
	@file		TunerDev.c
	@brief		Tuner Device Control
*/
/**************************************************************************************************/

#define pr_fmt(fmt) "tunctrl: " fmt

#include <linux/module.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/fs.h>
#include <linux/err.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/uaccess.h>

#include "gpio_def_ext.h"

#define TUNER_VREG_UV	2800000

struct tuner_spi_gpio {
	const char *label;
	bool out;
	int out_val;
};

/* The levels of the SPI pins to be set before using the tuner */
static const struct tuner_spi_gpio tuner_spi_gpios[] = {
	{ "qcom,spi-mosi-gpio", true, 0 },
	{ "qcom,spi-miso-gpio", false, 0 },
	{ "qcom,spi-csn-gpio", true, 1 },
	{ "qcom,spi-clk-gpio", true, 1 },
};

struct tuner_dev {
	struct miscdevice miscdev;
	struct mutex lock;
	struct regulator *vreg;
	bool vreg_enabled;
	int en_gpio;
	int spi_gpio[ARRAY_SIZE(tuner_spi_gpios)];
};

static int tuner_open(struct inode *inode, struct file *file)
{
	struct tuner_dev *tuner = container_of(file->private_data,
			struct tuner_dev, miscdev);

	return gpio_direction_output(tuner->en_gpio, 0);
}

static int tuner_vreg_disable(struct tuner_dev *tuner)
{
	int ret;

	if (!tuner->vreg_enabled)
		return 0;

	ret = regulator_disable(tuner->vreg);
	if (ret) {
		pr_err("unable to disable regulator. ret=%d\n", ret);
		return ret;
	}
	tuner->vreg_enabled = false;

	return 0;
}

static int tuner_vreg_enable(struct tuner_dev *tuner)
{
	int ret, i;

	if (tuner->vreg_enabled)
		return 0;

	ret = regulator_enable(tuner->vreg);
	if (ret) {
		pr_err("unable to enable regulator. ret=%d\n", ret);
		return ret;
	}
	tuner->vreg_enabled = true;

	for (i = 0; i < ARRAY_SIZE(tuner_spi_gpios); i++) {
		if (tuner_spi_gpios[i].out)
			ret = gpio_direction_output(tuner->spi_gpio[i],
					tuner_spi_gpios[i].out_val);
		else
			ret = gpio_direction_input(tuner->spi_gpio[i]);
		if (ret) {
			pr_err("unable to set direction of %s. ret=%d\n",
				tuner_spi_gpios[i].label, ret);
			tuner_vreg_disable(tuner);
			return ret;
		}
	}

	return 0;
}

static long tuner_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct tuner_dev *tuner = container_of(file->private_data,
			struct tuner_dev, miscdev);
	void __user *argp = (void __user *)arg;
	ioctl_cmd io_cmd;
	int ret = 0;

	if (copy_from_user(&io_cmd, argp, sizeof(io_cmd)))
		return -EFAULT;

	switch (cmd) {
	case IOC_GPIO_VAL_SET:
		if (io_cmd.id != GPIO_DTVEN_PORTID)
			return -EINVAL;
		gpio_set_value_cansleep(tuner->en_gpio, io_cmd.val);
		break;
	case IOC_GPIO_VAL_GET:
		if (io_cmd.id != GPIO_DTVEN_PORTID)
			return -EINVAL;
		io_cmd.val = gpio_get_value_cansleep(tuner->en_gpio);
		if (copy_to_user(argp, &io_cmd, sizeof(io_cmd)))
			return -EFAULT;
		break;
	case IOC_VREG_ENABLE:
		mutex_lock(&tuner->lock);
		ret = tuner_vreg_enable(tuner);
		mutex_unlock(&tuner->lock);
		break;
	case IOC_VREG_DISABLE:
		mutex_lock(&tuner->lock);
		ret = tuner_vreg_disable(tuner);
		mutex_unlock(&tuner->lock);
		break;
	case IOC_CLK_ENABLE:
	case IOC_CLK_DISABLE:
	case IOC_HW_REV_GET:
	case IOC_PERF_LOCK:
	case IOC_PERF_UNLOCK:
	case IOC_VREG12V_ENABLE:
	case IOC_VREG12V_DISABLE:
		/* The user space calls them, but there is nothing to do */
		break;
	default:
		return -ENOTTY;
	}

	return ret ? -EINVAL : 0;
}

static const struct file_operations tuner_fops = {
	.owner				= THIS_MODULE,
	.compat_ioctl		= tuner_ioctl,
	.unlocked_ioctl		= tuner_ioctl,
	.open				= tuner_open,
};

static int tuner_get_gpio(struct device *dev, const char *label)
{
	int gpio, ret;

	gpio = of_get_named_gpio(dev->of_node, label, 0);
	if (gpio < 0) {
		if (gpio != -EPROBE_DEFER)
			dev_err(dev, "failed to get %s. ret=%d\n", label, gpio);
		return gpio;
	}

	ret = devm_gpio_request(dev, gpio, label);
	if (ret) {
		dev_err(dev, "failed to request %s. ret=%d\n", label, ret);
		return ret;
	}

	return gpio;
}

static int tuner_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tuner_dev *tuner;
	int ret, i;

	tuner = devm_kzalloc(dev, sizeof(*tuner), GFP_KERNEL);
	if (!tuner)
		return -ENOMEM;

	mutex_init(&tuner->lock);

	tuner->vreg = devm_regulator_get(dev, "vdd");
	if (IS_ERR(tuner->vreg)) {
		ret = PTR_ERR(tuner->vreg);
		if (ret != -EPROBE_DEFER)
			dev_err(dev, "failed to get regulator. ret=%d\n", ret);
		return ret;
	}

	ret = regulator_set_voltage(tuner->vreg, TUNER_VREG_UV, TUNER_VREG_UV);
	if (ret) {
		dev_err(dev, "failed to set voltage. ret=%d\n", ret);
		return ret;
	}

	tuner->en_gpio = tuner_get_gpio(dev, "qcom,dtv-en-gpio");
	if (tuner->en_gpio < 0)
		return tuner->en_gpio;

	for (i = 0; i < ARRAY_SIZE(tuner_spi_gpios); i++) {
		tuner->spi_gpio[i] = tuner_get_gpio(dev,
				tuner_spi_gpios[i].label);
		if (tuner->spi_gpio[i] < 0)
			return tuner->spi_gpio[i];
	}

	tuner->miscdev.minor = MISC_DYNAMIC_MINOR;
	tuner->miscdev.name = "tunctrl";
	tuner->miscdev.fops = &tuner_fops;
	tuner->miscdev.parent = dev;

	ret = misc_register(&tuner->miscdev);
	if (ret)
		dev_err(dev, "failed to register device. ret=%d\n", ret);

	return ret;
}

static const struct of_device_id tuner_match_table[] = {
	{ .compatible = "tunctrl" },
	{ },
};
MODULE_DEVICE_TABLE(of, tuner_match_table);

static struct platform_driver tuner_driver = {
	.probe = tuner_probe,
	.driver = {
		.name = "tunctrl",
		.of_match_table = tuner_match_table,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(tuner_driver);

MODULE_LICENSE("GPL");
