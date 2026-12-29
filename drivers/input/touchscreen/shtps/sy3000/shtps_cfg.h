/* drivers/input/touchscreen/shtps/sy3000/shtps_cfg.h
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
#ifndef __SHTPS_CFG_H__
#define __SHTPS_CFG_H__
/* --------------------------------------------------------------------------- */

#include <linux/input/shtps_dev.h>
/* --------------------------------------------------------------------------- */
#if defined(CONFIG_SHTPS_SY3000_PRJ_001380)
	#include "prj-001380/shtps_cfg_prj-001380.h"

#elif defined(CONFIG_SHTPS_SY3000_PRJ_001719)
	#include "prj-001719/shtps_cfg_prj-001719.h"
	
#else
	#include "prj-001380/shtps_cfg_prj-001380.h"

#endif

/* --------------------------------------------------------------------------- */
#endif	/* __SHTPS_CFG_H__ */

