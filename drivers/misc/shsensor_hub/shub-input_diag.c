/* drivers/sharp/shsensor_hub/ml630q790/shub-input_diag.c
 *
 * Copyright (C) 2014 Sharp Corporation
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

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/uaccess.h>
#include <soc/qcom/sh_smem.h>

#include "shub_io.h"
#include "ml630q790.h"

#define MISC_DEV_NAME  "shub_io_diag"

#define SHUB_ACC_SHIFT_VAL     2

static const struct of_device_id shub_of_match_tb_diag[] = {
    { .compatible = "sharp,shub_diag" ,},
    {}
};

static long shub_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    void __user *argp = (void __user *)arg;
    int32_t ret;

    switch (cmd) {
    case SHUB_DIAG_ACC_SET_CAL:
        {
            sharp_smem_common_type *sh_smem_common;
            struct IoctlDiagAccCalibration res;

            sh_smem_common = sh_smem_get_common_address();
            if (sh_smem_common == NULL || sh_smem_common->sh_shub_offset_acc_flg != 1)
                break;

            res.AccCal[0] = sh_smem_common->sh_shub_offset_acc_xyz[0] >> SHUB_ACC_SHIFT_VAL;
            res.AccCal[1] = sh_smem_common->sh_shub_offset_acc_xyz[1] >> SHUB_ACC_SHIFT_VAL;
            res.AccCal[2] = sh_smem_common->sh_shub_offset_acc_xyz[2] >> SHUB_ACC_SHIFT_VAL;
            ret = shub_set_acc_offset(&res.AccCal[0]);
            if (ret) {
                printk("error : shub_set_acc_offset(cmd = SHUB_DIAG_ACC_SET_CAL)ret=%d\n", ret);
                return -EFAULT;
            }
        }
        break;
    case SHUB_DIAG_MAG_SET_CAL:
        {
            struct IoctlDiagMagCalibration res;

            if (copy_from_user(&res, argp, sizeof(res))) {
                printk("error : copy_from_user(cmd = SHUB_DIAG_MAG_SET_CAL)\n");
                return -EFAULT;
            }

            ret = shub_cal_mag_axis_interfrence(&res.MagCal[0]);
            if (ret) {
                printk("error : shub_cal_mag_axis_interfrence(cmd = SHUB_DIAG_MAG_SET_CAL)ret=%d\n", ret);
                return -EFAULT;
            }
        }
        break;
    default:
        return -ENOTTY;
    }
    return 0;
}

static const struct file_operations shub_fops = {
    .owner   = THIS_MODULE,
    .unlocked_ioctl = shub_ioctl,
#ifdef CONFIG_COMPAT
    .compat_ioctl   = shub_ioctl,
#endif
};

static struct miscdevice shub_device = {
    .minor = MISC_DYNAMIC_MINOR,
    .name  = MISC_DEV_NAME,
    .fops  = &shub_fops,
};

static int32_t shub_probe_diag(struct platform_device *pfdev)
{
    int32_t ret;

    ret = shub_connect_check();
    if (ret)
        return ret;

    ret = misc_register(&shub_device);
    if (ret)
        printk("%s: shub_io_device register failed\n", MISC_DEV_NAME);

    return ret;
}

static int32_t shub_remove_diag(struct platform_device *pfdev)
{
    misc_deregister(&shub_device);
    return 0;
}

static struct platform_driver shub_diag_driver = {
    .probe = shub_probe_diag,
    .remove = shub_remove_diag,
    .driver = {
        .name = "shub_dev_diag",
        .of_match_table = shub_of_match_tb_diag,
    },
};

int shub_diag_init(void)
{
    return platform_driver_register(&shub_diag_driver);
}

void shub_diag_exit(void)
{
    platform_driver_unregister(&shub_diag_driver);
}

MODULE_DESCRIPTION("SensorHub Input Device (misc)");
MODULE_AUTHOR("LAPIS SEMICOMDUCTOR");
MODULE_LICENSE("GPL v2");
