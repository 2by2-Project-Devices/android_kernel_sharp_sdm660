/***************************************************************************************/
/* 
	@file		shdtv_spi.c
	@brief		SPI I/F driver for FC8180
	@author		[SC] miya
	@version	1.0
	@note		2015/03/01

	Copyright (c) 2015 Sharp Corporation
*/
/***************************************************************************************/

#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/uaccess.h>
#include <linux/fs.h>
#include <linux/spi/spi.h>
#include <linux/wakelock.h>
#include <linux/slab.h>

#define SHDTV_SPI_NAME				"shdtvspi"
#define SHDTV_SPI_CLK_SPEED			(4800000)
#define SHDTV_SPI_BIT_WORD			(8)
#define SHDTV_SPI_TSP_READ_NUM		(15)
#define SHDTV_SPI_READ_SIZE			(188 * SHDTV_SPI_TSP_READ_NUM)
#define SHDTV_SPI_TSP_ADDR			(0x0008)

struct shdtv_spi_drv {
	struct spi_device	*spi;
	struct miscdevice	miscdev;
	struct wake_lock	wake_lock;
	struct mutex		io_lock;
	int					users;
	unsigned char		*rbuf;
	/* It may be mapped for DMA, so it must not be on the stack */
	unsigned char		senddata[5] ____cacheline_aligned;
};

static int shdtv_spi_read8(struct shdtv_spi_drv *ctrl, unsigned long adr)
{
	unsigned char *senddata = ctrl->senddata;
	struct spi_transfer xfer = {
		.bits_per_word	= SHDTV_SPI_BIT_WORD,
		.speed_hz		= SHDTV_SPI_CLK_SPEED,
	};
	int ret;

	senddata[0] = (unsigned char)(adr & 0x00FF);
	senddata[1] = (unsigned char)((adr & 0xFF00) >> 8);
	senddata[2] = 0x40;										/* LEN[18:16] = 0	*/
	senddata[3] = 0x0B;										/* LEN[15:8] = 0x0B	*/
	senddata[4] = 0x04;										/* LEN[7:0] = 0x04	*/	/* LEN[18:0] = 0x00B04 = 2820 = 188*15 */

	/* Write 5 config bytes */
	xfer.tx_buf = senddata;
	xfer.len = sizeof(ctrl->senddata);
	ret = spi_sync_transfer(ctrl->spi, &xfer, 1);
	if (ret)
		return ret;

	/* M receives data from S */
	xfer.tx_buf = NULL;
	xfer.rx_buf = ctrl->rbuf;
	xfer.len = SHDTV_SPI_READ_SIZE;
	return spi_sync_transfer(ctrl->spi, &xfer, 1);
}

static int shdtvspi_open(struct inode *inode, struct file *file)
{
	struct shdtv_spi_drv *ctrl = container_of(file->private_data,
			struct shdtv_spi_drv, miscdev);

	mutex_lock(&ctrl->io_lock);
	if (!ctrl->users++)
		wake_lock(&ctrl->wake_lock);
	mutex_unlock(&ctrl->io_lock);

	return 0;
}

static int shdtvspi_close(struct inode *inode, struct file *file)
{
	struct shdtv_spi_drv *ctrl = container_of(file->private_data,
			struct shdtv_spi_drv, miscdev);

	mutex_lock(&ctrl->io_lock);
	if (!--ctrl->users)
		wake_unlock(&ctrl->wake_lock);
	mutex_unlock(&ctrl->io_lock);

	return 0;
}

static ssize_t shdtvspi_read(struct file *file, char __user *buf, size_t count,
			     loff_t *offset)
{
	struct shdtv_spi_drv *ctrl = container_of(file->private_data,
			struct shdtv_spi_drv, miscdev);
	ssize_t ret;

	/* The user space expects 0 when nothing was read */
	if (count < SHDTV_SPI_READ_SIZE)
		return 0;

	mutex_lock(&ctrl->io_lock);
	ret = shdtv_spi_read8(ctrl, SHDTV_SPI_TSP_ADDR);
	if (ret) {
		dev_err(&ctrl->spi->dev, "failed to read. ret=%zd\n", ret);
		ret = 0;
	} else if (copy_to_user(buf, ctrl->rbuf, SHDTV_SPI_READ_SIZE)) {
		ret = -EFAULT;
	} else {
		ret = SHDTV_SPI_READ_SIZE;
	}
	mutex_unlock(&ctrl->io_lock);

	return ret;
}

static const struct file_operations shdtvspi_fops = {
	.owner          = THIS_MODULE,
	.open           = shdtvspi_open,
	.release        = shdtvspi_close,
	.read           = shdtvspi_read,
};

static int shdtv_dev_spi_probe(struct spi_device *spi)
{
	struct shdtv_spi_drv *ctrl;
	int ret;

	ctrl = devm_kzalloc(&spi->dev, sizeof(*ctrl), GFP_KERNEL);
	if (!ctrl)
		return -ENOMEM;

	ctrl->rbuf = devm_kmalloc(&spi->dev, SHDTV_SPI_READ_SIZE, GFP_KERNEL);
	if (!ctrl->rbuf)
		return -ENOMEM;

	ret = spi_setup(spi);
	if (ret) {
		dev_err(&spi->dev, "spi_setup() failed. ret=%d\n", ret);
		return ret;
	}

	ctrl->spi = spi;
	mutex_init(&ctrl->io_lock);
	wake_lock_init(&ctrl->wake_lock, WAKE_LOCK_SUSPEND, "shdtvspi_wake_lock");

	ctrl->miscdev.minor = MISC_DYNAMIC_MINOR;
	ctrl->miscdev.name = SHDTV_SPI_NAME;
	ctrl->miscdev.fops = &shdtvspi_fops;
	ctrl->miscdev.parent = &spi->dev;

	ret = misc_register(&ctrl->miscdev);
	if (ret) {
		dev_err(&spi->dev, "misc_register() failed. ret=%d\n", ret);
		wake_lock_destroy(&ctrl->wake_lock);
	}

	return ret;
}

static const struct of_device_id shdtv_dev_spi_table[] = {
	{ .compatible = "sharp,shdtv_spi" },
	{ },
};

static struct spi_driver shdtv_dev_driver = {
	.probe = shdtv_dev_spi_probe,
	.driver = {
		.of_match_table = shdtv_dev_spi_table,
		.name = "shdtv_spi",
		.suppress_bind_attrs = true,
	},
};
builtin_driver(shdtv_dev_driver, spi_register_driver);

MODULE_LICENSE("GPL");
