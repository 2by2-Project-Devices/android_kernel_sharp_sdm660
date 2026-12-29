/*
 *  shub-spi.c - Linux kernel modules for Sensor Hub
 *
 *  Copyright (C) 2014 LAPIS SEMICONDUCTOR CO., LTD.
 *
 *  This file is based on :
 *    ml610q792.c - Linux kernel modules for acceleration sensor
 *    http://android-dev.kyocera.co.jp/source/versionSelect_URBANO.html
 *    (C) 2012 KYOCERA Corporation
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program; if not, write to the Free Software
 *  Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
 */
#include <linux/moduleparam.h>
#include <linux/input-polldev.h>

#include <linux/uaccess.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/delay.h>
#include <linux/wakelock.h>

#include <linux/module.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/hrtimer.h>
#include <linux/platform_device.h>
#include <linux/io.h>
#include <linux/poll.h>
#include <linux/types.h>
#include "ml630q790.h"
#include <linux/sched.h>
#include <linux/miscdevice.h>

#define SSIO_MASK_WRITE              (0x7f)
#define SSIO_MASK_READ               (0x80)

static int32_t spi_probe( struct spi_device *client );
static int32_t spi_remove( struct spi_device *client );
static int32_t pm_suspend( struct device *dev );
static int32_t pm_resume( struct device *dev );
static void    spi_shutdown( struct spi_device *client );

static struct spi_device *client_mcu;

/* The stack is not suitable for DMA with CONFIG_VMAP_STACK */
static DEFINE_MUTEX(shub_spi_lock);
static uint8_t shub_spi_buf[FIFO_SIZE + 128] ____cacheline_aligned;

static int shub_acc_axis_val = 0;
static int shub_gyro_axis_val = 0;
static int shub_mag_axis_val = 0;

static const struct of_device_id shshub_dev_dt_match[] = {
	{ .compatible = "sharp,sensorhub",},
	{}
};

static const struct dev_pm_ops shub_pm_ops = {
    .suspend     = pm_suspend,
    .resume      = pm_resume,
};

static struct spi_driver interface_driver = {
    .probe       = spi_probe,
    .driver = {
        .name    = SENOSR_HUB_DRIVER_NAME,
        .bus     = &spi_bus_type,
        .pm      = &shub_pm_ops,
        .of_match_table = shshub_dev_dt_match,
    },
    .remove      = spi_remove,
    .shutdown    = spi_shutdown,
};

static int32_t spi_remove( struct spi_device *client )
{
    return shub_remove();
}

static int32_t pm_suspend( struct device *dev )
{
    shub_suspend(dev);
    return 0;
}

static int32_t pm_resume( struct device *dev )
{
    shub_resume(dev);
    return 0;
}

static void spi_shutdown( struct spi_device *client )
{
}

static int32_t spi_probe( struct spi_device *client )
{
    int rc;
    struct device_node *np = client->dev.of_node;
    u32 temp_val;
    rc = of_property_read_u32(np, "shub,shub_acc_axis_val", &temp_val);
    if (rc) {
        printk("[shub]Unable to read. shub,shub_acc_axis_val\n");
        shub_acc_axis_val = 0;
    }
    else {
        shub_acc_axis_val = temp_val;
    }

    rc = of_property_read_u32(np, "shub,shub_gyro_axis_val", &temp_val);
    if (rc) {
        printk("[shub]Unable to read. shub,shub_gyro_axis_val\n");
        shub_gyro_axis_val = 0;
    }
    else {
        shub_gyro_axis_val = temp_val;
    }

    rc = of_property_read_u32(np, "shub,shub_mag_axis_val", &temp_val);
    if (rc) {
        printk("[shub]Unable to read. shub,shub_mag_axis_val\n");
        shub_mag_axis_val = 0;
    }
    else {
        shub_mag_axis_val = temp_val;
    }

    rc = shub_set_gpio_no(client);
    if (rc)
        return rc;

    client_mcu = client;
    client_mcu->bits_per_word = 8;

    client_mcu->max_speed_hz = 4*1000*1000;

    return shub_probe();
}

int shub_spi_init(void)
{
    int ret;
    ret = spi_register_driver(&interface_driver);
    if(ret != 0){
        printk("[shub] can't regist spi driver ret=%d\n", ret);
    }
    return ret;
}

void shub_spi_exit(void)
{
    spi_unregister_driver(&interface_driver);
}

int32_t hostif_write_proc(uint8_t adr, const uint8_t *data, uint16_t size)
{
    int32_t ret = 0;
    struct spi_message  message;
    struct spi_transfer transfer;
    uint8_t *send_data = shub_spi_buf;

    if((data == NULL) || (size == 0) || (size >= sizeof(shub_spi_buf))){
        printk("[shub] SPI write input error(data=%pK, size=%d)\n", data, size);
        return -1;
    }

    mutex_lock(&shub_spi_lock);
    send_data[0] = adr;
    memcpy(&send_data[1], data, size);
    memset(&transfer, 0, sizeof(transfer));

    adr &= SSIO_MASK_WRITE;

    spi_message_init(&message);

    transfer.tx_buf = send_data;
    transfer.rx_buf = NULL;
    transfer.len    = 1 + size;
    transfer.speed_hz = 2*1000*1000;
    spi_message_add_tail(&transfer, &message);

    ret = spi_sync(client_mcu, &message);
    if(ret < 0){
        printk("[shub] SPI write error(ret=%d, adr=0x%02x, size=%d)\n", ret, adr, size);
    }
    mutex_unlock(&shub_spi_lock);

    return ret;
}
int32_t hostif_read_proc(uint8_t adr, uint8_t *data, uint16_t size)
{
    int32_t ret = 0;
    struct spi_message  message;
    struct spi_transfer transfer[1];
    int i;
    uint16_t r_len = size;
    uint8_t *txbuf_p;
    uint8_t *rxbuf_p;
    uint8_t *r_buff = shub_spi_buf;

    if( (data == NULL) || (size == 0)){
        printk("[shub] SPI read input error(data=%pK, size=%d)\n", data, size);
        return -1;
    }

    if(r_len > FIFO_SIZE){
        printk("[shub] SPI read size error(size=%d)\n", size);
        r_len = FIFO_SIZE;
    }

    mutex_lock(&shub_spi_lock);
    memset(r_buff, 0, FIFO_SIZE + 2);
    memset(&transfer, 0, sizeof(transfer));

    adr |= SSIO_MASK_READ;
    r_buff[0] = adr;
    txbuf_p = &r_buff[0];
    rxbuf_p = &r_buff[1];

    spi_message_init(&message);

    transfer[0].tx_buf = txbuf_p;
    transfer[0].rx_buf = rxbuf_p;
    transfer[0].len    = r_len + 1;
    transfer[0].speed_hz = 2*1000*1000;
    spi_message_add_tail(&transfer[0], &message);

    ret = spi_sync(client_mcu, &message);
    if(ret < 0){
        printk("[shub] read error(ret=%d, adr=0x%02x, size=%d)\n", ret, adr, (r_len+1));
    }

    rxbuf_p += 1;
    for(i = 0;i < r_len;i++){
        *data++ = *rxbuf_p++;
    }
    mutex_unlock(&shub_spi_lock);

    return ret;
}

int shub_get_acc_axis_val(void)
{
    printk("[shub]acc_axis_val=%d\n", shub_acc_axis_val);
    return shub_acc_axis_val;
}

int shub_get_gyro_axis_val(void)
{
    printk("[shub]gyro_axis_val=%d\n", shub_gyro_axis_val);
    return shub_gyro_axis_val;
}

int shub_get_mag_axis_val(void)
{
    printk("[shub]mag_axis_val=%d\n", shub_mag_axis_val);
    return shub_mag_axis_val;
}

MODULE_DESCRIPTION("SensorHub SPI Driver");
MODULE_AUTHOR("LAPIS SEMICONDUCTOR");
MODULE_LICENSE("GPL v2");
