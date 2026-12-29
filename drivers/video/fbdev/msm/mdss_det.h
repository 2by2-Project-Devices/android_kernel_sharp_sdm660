/* drivers/video/fbdev/msm/mdss_det.h  (Display Driver)
 *
 * Copyright (C) 2017 SHARP CORPORATION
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

#ifndef MDSS_DET_H
#define MDSS_DET_H

#include "mdss_fb.h"
#include "mdss_dsi.h"

extern int mdss_det_init(struct msm_fb_data_type *mfd);
extern int mdss_det_disponchk(struct mdss_dsi_ctrl_pdata *ctrl);
extern int mdss_det_post_panel_on(struct mdss_panel_data *pdata);
extern int mdss_dsi_pre_panel_off(struct mdss_panel_data *pdata);
extern bool mdss_det_is_retry_over(void);

#endif /* MDSS_DET_H */
