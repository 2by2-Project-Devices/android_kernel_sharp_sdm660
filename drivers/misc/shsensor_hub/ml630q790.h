/*
 *  ml630q790.h - Linux kernel modules for Sensor Hub
 *
 *  Copyright (C) 2012-2014 LAPIS SEMICONDUCTOR CO., LTD.
 *
 *  This file is based on :
 *    ml610q792.h - Linux kernel modules for acceleration sensor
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

#ifndef _ML630Q790_H_
#define _ML630Q790_H_
#include <linux/spi/spi.h>
#include <linux/i2c.h>
#include <linux/poll.h>
#include <linux/input.h>
#include "shub_io.h"

// SOFT SW

#define SENOSR_HUB_I2C_SLAVE_ADDRESS (0x2f)
#define SENOSR_HUB_DRIVER_NAME    "sensorhub"

#define SHUB_ACTIVE_ACC                   (0x00000010)
#define SHUB_ACTIVE_PEDOM                 (0x00000020)
#define SHUB_ACTIVE_PEDOM_NO_NOTIFY       (0x00000040)
#define SHUB_ACTIVE_EXT_PEDOM             (0x00000080)
#define SHUB_ACTIVE_EXT_TOTAL_STATUS      (0x00000100)
#define SHUB_ACTIVE_DEVICE_ORI            (0x00000200)
#define SHUB_ACTIVE_TWIST                 (0x00000400)
#define SHUB_ACTIVE_SHEX_ACC              (0x00000800)

#define SHUB_ACTIVE_GYRO                  (0x00001000)
#define SHUB_ACTIVE_MAG                   (0x00002000)
#define SHUB_ACTIVE_BARO                  (0x00004000)

#define SHUB_ACTIVE_ORI                   (0x00008000)
#define SHUB_ACTIVE_GRAVITY               (0x00010000)
#define SHUB_ACTIVE_LACC                  (0x00020000)
#define SHUB_ACTIVE_RV                    (0x00040000)
#define SHUB_ACTIVE_RV_NONMAG             (0x00080000)
#define SHUB_ACTIVE_RV_NONGYRO            (0x00100000)

#define SHUB_ACTIVE_GYROUNC               (0x00400000)
#define SHUB_ACTIVE_MAGUNC                (0x00800000)
#define SHUB_ACTIVE_PEDODEC               (0x01000000)
#define SHUB_ACTIVE_SIGNIFICANT           (0x02000000)

#define SHUB_ACTIVE_GDEC                  (0x08000000)
#define SHUB_ACTIVE_MOTIONDEC             (0x10000000)
#define SHUB_ACTIVE_PEDODEC_NO_NOTIFY     (0x20000000)
#define SHUB_ACTIVE_PICKUP                (0x40000000)

#define SHUB_ACTIVE_ERROR                 (0x80000000)

// Sensor All
#define ACTIVE_FUNC_MASK (\
        SHUB_ACTIVE_ACC                   | \
        SHUB_ACTIVE_PEDOM                 | \
        SHUB_ACTIVE_PEDOM_NO_NOTIFY       | \
        SHUB_ACTIVE_SHEX_ACC              | \
        SHUB_ACTIVE_SIGNIFICANT           | \
        SHUB_ACTIVE_GYRO                  | \
        SHUB_ACTIVE_MAG                   | \
        SHUB_ACTIVE_BARO                  | \
        SHUB_ACTIVE_ORI                   | \
        SHUB_ACTIVE_GRAVITY               | \
        SHUB_ACTIVE_LACC                  | \
        SHUB_ACTIVE_RV                    | \
        SHUB_ACTIVE_RV_NONMAG             | \
        SHUB_ACTIVE_RV_NONGYRO            | \
        SHUB_ACTIVE_GYROUNC               | \
        SHUB_ACTIVE_MAGUNC                | \
        SHUB_ACTIVE_MOTIONDEC             | \
        SHUB_ACTIVE_PICKUP                | \
        SHUB_ACTIVE_DEVICE_ORI            | \
        SHUB_ACTIVE_GDEC                  | \
        SHUB_ACTIVE_PEDODEC_NO_NOTIFY     | \
        SHUB_ACTIVE_EXT_PEDOM             | \
        SHUB_ACTIVE_EXT_TOTAL_STATUS      | \
        SHUB_ACTIVE_PEDODEC)

#define ACC_GROUP_MASK  (SHUB_ACTIVE_ACC  | SHUB_ACTIVE_SHEX_ACC )
#define GYRO_GROUP_MASK (SHUB_ACTIVE_GYRO | SHUB_ACTIVE_GYROUNC )
#define MAG_GROUP_MASK  (SHUB_ACTIVE_MAG  | SHUB_ACTIVE_MAGUNC )
#define BARO_GROUP_MASK (SHUB_ACTIVE_BARO)

// App Task : ACC Enable
#define APPTASK_GROUP_ACC_MASK (\
        SHUB_ACTIVE_PEDOM                 | \
        SHUB_ACTIVE_PEDOM_NO_NOTIFY       | \
        SHUB_ACTIVE_SIGNIFICANT           | \
        SHUB_ACTIVE_MOTIONDEC             | \
        SHUB_ACTIVE_PICKUP                | \
        SHUB_ACTIVE_DEVICE_ORI            | \
        SHUB_ACTIVE_EXT_PEDOM             | \
        SHUB_ACTIVE_PEDODEC_NO_NOTIFY     | \
        SHUB_ACTIVE_PEDODEC)

// App Task : GYRO Enable
#define APPTASK_GROUP_GYRO_MASK (\
        SHUB_ACTIVE_TWIST)

// App Task : MAG Enable
#define APPTASK_GROUP_MAG_MASK            0

// App Task : ALL
#define APPTASK_GROUP_MASK                ( \
        APPTASK_GROUP_ACC_MASK            | \
        APPTASK_GROUP_GYRO_MASK           | \
        APPTASK_GROUP_MAG_MASK)

// Fusion Task : ACC + GYRO + MAG Enable
#define FUSION_9AXIS_GROUP_MASK (\
        SHUB_ACTIVE_ORI                   |\
        SHUB_ACTIVE_GRAVITY               |\
        SHUB_ACTIVE_LACC                  |\
        SHUB_ACTIVE_RV                    |\
        SHUB_ACTIVE_RV_NONMAG)

// Fusion Task : ACC + GYRO Enable
#define FUSION_6AXIS_ACC_GYRO_MASK        0

// Fusion Task : ACC + MAG Enable
#define FUSION_6AXIS_ACC_MAG_MASK (\
        SHUB_ACTIVE_RV_NONGYRO )

// Fusion Task : GYRO + MAG Enable
#define FUSION_6AXIS_GYRO_MAG_MASK (\
        SHUB_ACTIVE_TWIST)

// Fusion Task : ALL
#define FUSION_GROUP_MASK (\
        FUSION_9AXIS_GROUP_MASK           | \
        FUSION_6AXIS_ACC_GYRO_MASK        | \
        FUSION_6AXIS_ACC_MAG_MASK         | \
        FUSION_6AXIS_GYRO_MAG_MASK)

// Fusion Task : ACC Sensor
#define FUSION_GROUP_ACC_MASK (\
        FUSION_9AXIS_GROUP_MASK           | \
        FUSION_6AXIS_ACC_GYRO_MASK        | \
        FUSION_6AXIS_ACC_MAG_MASK)

// Fusion Task : GYRO Sensor
#define FUSION_GROUP_GYRO_MASK (\
        FUSION_9AXIS_GROUP_MASK           | \
        FUSION_6AXIS_ACC_GYRO_MASK        | \
        FUSION_6AXIS_GYRO_MAG_MASK)

// Fusion Task : MAG Sensor
#define FUSION_GROUP_MAG_MASK (\
        FUSION_9AXIS_GROUP_MASK           | \
        FUSION_6AXIS_ACC_MAG_MASK         | \
        FUSION_6AXIS_GYRO_MAG_MASK)

// ACC Sensor
#define ACTIVE_ACC_GROUP_MASK (\
        FUSION_9AXIS_GROUP_MASK           | \
        FUSION_6AXIS_ACC_GYRO_MASK        | \
        FUSION_6AXIS_ACC_MAG_MASK         | \
        ACC_GROUP_MASK                    | \
        APPTASK_GROUP_ACC_MASK            | \
        SHUB_ACTIVE_GDEC)

// GYRO Sensor
#define ACTIVE_GYRO_GROUP_MASK (\
        GYRO_GROUP_MASK                   | \
        FUSION_9AXIS_GROUP_MASK           | \
        FUSION_6AXIS_ACC_GYRO_MASK        | \
        FUSION_6AXIS_GYRO_MAG_MASK)

// MAG Sensor
#define ACTIVE_MAG_GROUP_MASK  ( \
        GYRO_GROUP_MASK                   | \
        MAG_GROUP_MASK                    | \
        FUSION_9AXIS_GROUP_MASK           | \
        FUSION_6AXIS_ACC_MAG_MASK         | \
        FUSION_6AXIS_GYRO_MAG_MASK)

#define PEDOM_GROUP_MASK (\
        SHUB_ACTIVE_SIGNIFICANT           | \
        SHUB_ACTIVE_PEDOM                 | \
        SHUB_ACTIVE_PEDOM_NO_NOTIFY       | \
        SHUB_ACTIVE_PEDODEC_NO_NOTIFY     | \
        SHUB_ACTIVE_PEDODEC)

#define STEPCOUNT_GROUP_MASK (\
        SHUB_ACTIVE_PEDOM                 | \
        SHUB_ACTIVE_PEDOM_NO_NOTIFY)

#define STEPDETECT_GROUP_MASK (\
        SHUB_ACTIVE_PEDODEC_NO_NOTIFY     | \
        SHUB_ACTIVE_PEDODEC)

/* 30min */
#define SHUB_TIMER_MAX            (30*60*1000)

/*
   Logging (batch mode)
   */
#define LOGGING_RAM_SIZE          (3*1024)
#define FIFO_SIZE                 (512)
#define PRM_SIZE                  (16)

// data size
#define DATA_SIZE_ACC                7
#define DATA_SIZE_MAG                8
#define DATA_SIZE_GYRO               7
#define DATA_SIZE_MAG_CAL_OFFSET     6
#define DATA_SIZE_GYRO_CAL_OFFSET    6
#define DATA_SIZE_ORI                8
#define DATA_SIZE_GRAVITY            7
#define DATA_SIZE_LINEARACC          7
#define DATA_SIZE_RVECT              9
#define DATA_SIZE_GEORV              10
#define DATA_SIZE_GAMERV             9
#define DATA_SIZE_PEDOCNT            10
#define DATA_SIZE_TOTALSTATUS        9

#define TIMER_RESO 5

#define SHUB_MAXG_A                  8 /* 8G (2G,4G,8G,16G) */
#if (SHUB_MAXG_A == 2)
#define SHUB_SET_RANG_VAL            0
#define ACC_CMN_MAX               2048
#define ACC_CMN_MIN              -2048
#elif (SHUB_MAXG_A == 4)
#define SHUB_SET_RANG_VAL            1
#define ACC_CMN_MAX               4096
#define ACC_CMN_MIN              -4096
#elif (SHUB_MAXG_A == 8)
#define SHUB_SET_RANG_VAL            2
#define ACC_CMN_MAX               8192
#define ACC_CMN_MIN              -8192
#else // (SHUB_MAXG_A == 16)
#define SHUB_SET_RANG_VAL            3
#define ACC_CMN_MAX              16384
#define ACC_CMN_MIN             -16384
#endif

#define MAG_CMN_MAX              20000
#define MAG_CMN_MIN             -20000
#define BARO_CMN_MAX            (1260*4096)
#define BARO_CMN_MIN            (260*4096)

enum{
    SHUB_INPUT_ACC,                 // [----] Accelerometer
    SHUB_INPUT_MAG,                 // [COM1] Magnetic Filed sensor
    SHUB_INPUT_GYRO,                // [COM2] Gyroscope
    SHUB_INPUT_GRAVITY,             // [COM3] Gravity
    SHUB_INPUT_LINEARACC,           // [COM3] Linear Acceleration
    SHUB_INPUT_ORI,                 // [----] Orientation
    SHUB_INPUT_RVECT,               // [----] Rotation Vector
    SHUB_INPUT_SIGNIFICANT,         // [COM5] Significant Motion
    SHUB_INPUT_GYROUNC,             // [COM2] Gyroscope Uncalibrated
    SHUB_INPUT_MAGUNC,              // [COM1] Magnetic Field sensor Uncalibrated
    SHUB_INPUT_GAMEROT,             // [COM4] Game Rotation Vector
    SHUB_INPUT_PEDO,                // [COM5] Step Counter
    SHUB_INPUT_PEDODET,             // [COM5] Step Detector
    SHUB_INPUT_GEORV,               // [COM4] Geomagnetic Rotation Vector
    SHUB_INPUT_DEVICE_ORI,          // [COM5] Device orientation
    SHUB_INPUT_BARO,                // [COM3] Barometric Pressure
    SHUB_INPUT_MAXNUM,              // max number
    SHUB_INPUT_META_DATA = 0x0100   // METADATA SHMDS_HUB_0601_05
};

enum{
    SHUB_GPIO_PIN_RESET,            // RESET
    SHUB_GPIO_PIN_BRMP,             // BRMP
    SHUB_GPIO_PIN_INT0,             // INT0
    SHUB_GPIO_PIN_MAXNUM            // max number
};

enum{
    SHUB_SAME_NOTIFY_GYRO,
    SHUB_SAME_NOTIFY_MAG,
    NUM_SHUB_SAME_NOTIFY_KIND
};

enum{
   SHUB_FUP_NO_COMMAND,
   SHUB_FUP_ERR_WRITE = 0xFFFF0001,
   SHUB_FUP_ERR_CHECK_ACCESS,
   SHUB_FUP_ERR_INIT_COMMON,
   SHUB_FUP_ERR_SET_PARAM
};

#define SHUB_PICKUP_ENABLE_PARAM     (0x26)

#define SHUB_DBG_TIME_INIT
#define SHUB_DBG_TIME_START
#define SHUB_DBG_TIME_END(cmd)

#define usleep(x)                 usleep_range(x,x+1)
#define monotonic_to_bootbased(x) get_monotonic_boottime(x)

static inline void shub_input_set_value(struct input_dev *dev, unsigned code, int value)
{
	if(value == 0){
		dev->absinfo[code].value = 1;
	}else{
		dev->absinfo[code].value = 0;
	}
}

#define SHUB_INPUT_VAL_CLEAR(dev, val ,value)      shub_input_set_value(dev, val, value)

static inline void shub_input_sync_init(struct input_dev *dev)
{
}

static inline void shub_input_first_report(struct input_dev *dev, int value)
{
    dev->absinfo[ABS_RUDDER].value = 0;
    input_report_abs(dev, ABS_RUDDER, value);
}

static inline void shub_set_param_first(struct input_dev *dev)
{
    input_set_abs_params(dev, ABS_RUDDER, 0, 0x1, 0, 0);
}

int shub_get_gpio_no(int gpio);
int shub_gpio_request(int gpio);
int shub_gpio_free(int gpio);
int shub_gpio_direction_input(int gpio);
int shub_gpio_set_value(int gpio, int data);
int shub_gpio_to_irq(int gpio);

void shub_qos_start(void);
void shub_qos_end(void);

int shub_set_gpio_no( struct spi_device *client );
int shub_spi_init(void);
void shub_spi_exit(void);
int32_t shub_suspend( struct device *dev );
int32_t shub_resume( struct device *dev );
void shub_user_reset(void);
int32_t shub_initialize( void );
int32_t shub_update_fw(bool boot, uint8_t *arg_iDataPage1, uint8_t *arg_iDataPage2, uint32_t arg_iLen);
int32_t shub_get_fw_version(uint8_t *arg_iData);
int32_t shub_get_sensors_data(int32_t type, int32_t* data);
int32_t shub_activate(int32_t arg_iSensType, int32_t arg_iEnable);
int32_t shub_activate_logging(int32_t arg_iSensType, int32_t arg_iEnable);
int32_t shub_set_delay(int32_t arg_iSensType, int32_t delay);
int32_t shub_set_delay_logging(int32_t arg_iSensType, int32_t delay);
int32_t shub_get_current_active(void);
int32_t shub_direct_hostcmd(uint16_t cmd, const uint8_t *prm, uint8_t *rslt);
int32_t shub_logging_flush(void);
int32_t shub_get_pedo_event( void );
int32_t shub_probe(void);
int32_t shub_remove(void);
void shub_debug_level_chg(int32_t lv);

int32_t shub_set_param(int32_t type,int32_t* data);
int32_t shub_get_param(int32_t type,int32_t* data);

int32_t shub_init_app(int32_t type);
int32_t shub_clear_data(int32_t type);
int32_t shub_get_data_pedometer(int32_t* data);
int32_t shub_get_data_normal_pedometer(int32_t* data);
int32_t shub_get_data_act_detection(int32_t* data);
int32_t shub_get_data_low_power(int32_t* data);
int32_t shub_get_data_motion(int32_t* data);

int32_t shub_read_sensor(uint8_t type, uint8_t addr ,uint8_t *data);
int32_t shub_write_sensor(uint8_t type, uint8_t addr ,uint8_t data);
int32_t shub_set_acc_offset(int32_t* offsets);
int32_t shub_get_acc_offset(int32_t* offsets);
int32_t shub_set_acc_position(int32_t type);
int32_t shub_set_mag_offset(int32_t* offsets);
int32_t shub_get_mag_offset(int32_t* offsets);
int32_t shub_set_mag_position(int32_t type);
int32_t shub_cal_mag_axis_interfrence(int32_t* mat);
int32_t shub_set_gyro_offset(int32_t* offsets);
int32_t shub_get_gyro_offset(int32_t* offsets);
int32_t shub_set_gyro_position(int32_t type);
int32_t shub_adjust_value(int32_t min,int32_t max,int32_t value);
int32_t shub_set_baro_offset(int32_t offset);
int32_t shub_get_baro_offset(int32_t* offset);

/* Input Subsystem */
void shub_input_report_acc(int32_t *data);
void shub_input_report_mag(int32_t *data);
void shub_input_report_gyro(int32_t *data);
void shub_input_report_gyro_uncal(int32_t *data);
void shub_input_report_mag_uncal(int32_t *data);
void shub_input_report_orien(int32_t *data);
void shub_input_report_grav(int32_t *data);
void shub_input_report_linear(int32_t *data);
void shub_input_report_rot(int32_t *data);
void shub_input_report_rot_gyro(int32_t *data);
void shub_input_report_rot_mag(int32_t *data);
void shub_input_report_stepdetect(int32_t *data);
void shub_input_report_stepcnt(int32_t *data);
void shub_input_report_significant(int32_t *data);
void shub_input_report_baro(int32_t *data);
bool shub_fw_update_check(void);
int32_t shub_connect_check(void);
void shub_input_report_exif_grav_det(bool send);
void shub_input_report_exif_ride_pause_det(bool send, int32_t info);
void shub_input_report_exif_pickup_det(void);
void shub_input_report_exif_twist_det(unsigned char info);
void shub_input_report_exif_mot_det(unsigned char det_info);
void shub_input_report_exif_shex_acc(int32_t *data);
void shub_input_report_exif_judge(void);
int shub_set_default_parameter(void);
int shub_set_default_ped_parameter(void);
void shub_set_already_md_flg(int data);
void shub_clr_already_md_flg(int data);
int shub_get_already_md_flg(void);
int shub_get_acc_axis_val(void);
int shub_get_gyro_axis_val(void);
int shub_get_mag_axis_val(void);
struct input_dev *shub_com_allocate_device(int inp_type, struct device *dev);
void shub_com_unregister_device(int inp_type);
int shub_get_exif_delay_ms(void);
void shub_set_enable_ped_exif_flg(int en);
void shub_exif_input_val_init(void);
void shub_set_param_exif_md_mode(int32_t *param);
void shub_set_exif_md_mode_flg(int32_t mode);
int32_t shub_get_exif_md_mode_flg(void);

int shub_mcu_init(void);
int shub_exif_init(void);
int shub_acc_init(void);
int shub_gyro_init(void);
int shub_mag_init(void);
int shub_orien_init(void);
int shub_linearacc_init(void);
int shub_rot_gyro_init(void);
int shub_grav_init(void);
int shub_gyrounc_init(void);
int shub_rot_mag_init(void);
int shub_mag_unc_init(void);
int shub_rot_init(void);
int shub_pedo_init(void);
int shub_pedodet_init(void);
int shub_signif_init(void);
int shub_devori_init(void);
int shub_diag_init(void);

void shub_devori_exit(void);
void shub_diag_exit(void);
void shub_signif_exit(void);
void shub_pedodet_exit(void);
void shub_pedo_exit(void);
void shub_rot_exit(void);
void shub_mag_unc_exit(void);
void shub_rot_mag_exit(void);
void shub_gyrounc_exit(void);
void shub_grav_exit(void);
void shub_rot_gyro_exit(void);
void shub_linearacc_exit(void);
void shub_orien_exit(void);
void shub_mag_exit(void);
void shub_gyro_exit(void);
void shub_acc_exit(void);
void shub_exif_exit(void);
void shub_mcu_exit(void);

void shub_suspend_acc(void);
void shub_suspend_mag(void);
void shub_suspend_mag_uncal(void);
void shub_suspend_gyro(void);
void shub_suspend_gyro_uncal(void);
void shub_suspend_orien(void);
void shub_suspend_grav(void);
void shub_suspend_linear(void);
void shub_suspend_rot(void);
void shub_suspend_rot_gyro(void);
void shub_suspend_rot_mag(void);
void shub_suspend_exif(void);
void shub_suspend_baro(void);

void shub_resume_acc(void);
void shub_resume_mag(void);
void shub_resume_mag_uncal(void);
void shub_resume_gyro(void);
void shub_resume_gyro_uncal(void);
void shub_resume_orien(void);
void shub_resume_grav(void);
void shub_resume_linear(void);
void shub_resume_rot(void);
void shub_resume_rot_gyro(void);
void shub_resume_rot_mag(void);
void shub_resume_exif(void);
void shub_resume_baro(void);

int32_t shub_get_sensor_activate_info(int kind);
int32_t shub_get_sensor_first_measure_info(int kind);
int shub_get_sensor_same_delay_flg(int kind);



int32_t shub_get_acc_delay_ms(void);

void shub_set_error_code(uint32_t mode);
uint32_t shub_get_error_code(void);

void shub_pedo_timer_stop(void);

void shub_input_report_devoriect(int32_t *data);

#endif /* _ML630Q790_H_ */
