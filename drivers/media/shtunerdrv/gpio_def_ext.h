/**************************************************************************************************/
/** 
	@file		gpio_def_ext.h
	@brief		GPIO Definition Header
*/
/**************************************************************************************************/

#ifndef GPIO_DEF_EXT
	#define GPIO_DEF_EXT

/* PORT ID */
#define GPIO_DTVEN_PORTID		1

/* IO CONTROL  */
typedef struct __ioctl_cmd{
	unsigned int id;
	unsigned int val;
} ioctl_cmd;

#define TUNERDRV_IOCTL_MAGIC 't'
#define IOC_GPIO_VAL_SET	_IOW(TUNERDRV_IOCTL_MAGIC, 0x01, int)
#define IOC_GPIO_VAL_GET	_IOR(TUNERDRV_IOCTL_MAGIC, 0x02, int)
#define IOC_VREG_ENABLE		_IOW(TUNERDRV_IOCTL_MAGIC, 0x03, int)
#define IOC_VREG_DISABLE	_IOW(TUNERDRV_IOCTL_MAGIC, 0x04, int)
#define IOC_CLK_ENABLE		_IOW(TUNERDRV_IOCTL_MAGIC, 0x05, int)
#define IOC_CLK_DISABLE		_IOW(TUNERDRV_IOCTL_MAGIC, 0x06, int)
#define IOC_HW_REV_GET		_IOR(TUNERDRV_IOCTL_MAGIC, 0x07, int)
#define IOC_PERF_LOCK		_IOW(TUNERDRV_IOCTL_MAGIC, 0x08, int)
#define IOC_PERF_UNLOCK		_IOW(TUNERDRV_IOCTL_MAGIC, 0x09, int)
#define IOC_VREG12V_ENABLE	_IOW(TUNERDRV_IOCTL_MAGIC, 0x0A, int)
#define IOC_VREG12V_DISABLE	_IOW(TUNERDRV_IOCTL_MAGIC, 0x0B, int)
#endif	//GPIO_DEF_EXT
