/* drivers/video/fbdev/msm/mdss_diag.h  (Display Driver)
 *
 * Copyright (C) 2014 SHARP CORPORATION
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

#ifndef MDSS_DIAG_H
#define MDSS_DIAG_H

#include "mdss_panel.h"

int mdss_diag_panel_trim(struct mdss_panel_data *pdata);
int mdss_diag_set_adjusted(struct mdss_panel_data *pdata);
#endif /* MDSS_DIAG_H */
