// SPDX-License-Identifier: GPL-2.0
/*
 * Glue between KernelSU-Next (legacy) and susfs.
 *
 * Upstream susfs patches these pieces into the KernelSU driver itself and
 * replaces its hooks. This driver already gets every event that susfs needs,
 * so everything is kept in this file and called from the existing places.
 *
 * Based on kernel_patches/KernelSU/10_enable_susfs_for_ksu.patch (v2.4.0) of
 * https://gitlab.com/simonpunk/susfs4ksu
 */
#include <linux/cred.h>
#include <linux/security.h>
#include <linux/string.h>
#include <linux/susfs.h>
#include <linux/workqueue.h>

#include "feature/susfs.h"
#include "klog.h" // IWYU pragma: keep
#include "policy/allowlist.h"
#include "selinux/selinux.h"

#define PRIV_APP_CONTEXT "u:r:priv_app:s0:c512,c768"

extern struct work_struct susfs_extra_works;

/* Also used by the susfs hooks in security/selinux/avc.c */
u32 susfs_ksu_sid __read_mostly;
u32 susfs_priv_app_sid __read_mostly;

bool susfs_is_current_ksu_domain(void)
{
	/* 0 is no valid SID: the policy is not loaded yet */
	return unlikely(susfs_ksu_sid && current_sid() == susfs_ksu_sid);
}

static void susfs_set_sid(const char *context, u32 *sid)
{
	int err = security_secctx_to_secid(context, strlen(context), sid);

	if (err) {
		pr_err("susfs: no sid for %s: %d\n", context, err);
		*sid = 0;
	}
}

void ksu_susfs_cache_sid(void)
{
	susfs_set_sid(KERNEL_SU_CONTEXT, &susfs_ksu_sid);
	susfs_set_sid(PRIV_APP_CONTEXT, &susfs_priv_app_sid);
}

void ksu_susfs_init(void)
{
	susfs_init();
}

void ksu_susfs_boot_completed(void)
{
	susfs_start_sdcard_monitor_fn();
}

void ksu_susfs_packages_changed(void)
{
	/* The uids behind the package names of the filters may have changed */
#ifdef CONFIG_KSU_SUSFS_PRIORITY_UID_FILTER
	susfs_parse_priority_app_strings();
#endif
#ifdef CONFIG_KSU_SUSFS_SUS_PATH
	susfs_parse_sus_path_app_strings();
#endif
}

/*
 * Mark the processes which zygote spawns, before they run any app code. The
 * flags are inherited, so the children of app zygotes are covered as well.
 */
void ksu_susfs_handle_setresuid(uid_t old_uid, uid_t new_uid)
{
	if (old_uid != 0 || !is_zygote(current_cred()))
		return;

	if (is_isolated_process(new_uid) ||
	    (is_appuid(new_uid) && ksu_uid_should_umount(new_uid))) {
		susfs_set_current_proc_no_su();
		susfs_set_current_proc_umounted();
		schedule_work(&susfs_extra_works);
		return;
	}

	if (!ksu_is_allow_uid_for_current(new_uid))
		susfs_set_current_proc_no_su();
}

/* The caller has to be root. The result is returned in the struct of the command. */
void ksu_susfs_handle_cmd(unsigned int cmd, void __user **arg)
{
	switch (cmd) {
#ifdef CONFIG_KSU_SUSFS_SUS_PATH
	case CMD_SUSFS_ADD_SUS_PATH:
		susfs_add_sus_path(arg);
		break;
	case CMD_SUSFS_ADD_SUS_PATH_LOOP:
		susfs_add_sus_path_loop(arg);
		break;
	case CMD_SUSFS_SET_SUS_PATH_UID_FILTER:
		susfs_set_sus_path_uid_filter(arg);
		break;
#endif
#ifdef CONFIG_KSU_SUSFS_SUS_MOUNT
	case CMD_SUSFS_HIDE_SUS_MNTS_FOR_NON_SU_PROCS:
		susfs_set_hide_sus_mnts_for_non_su_procs(arg);
		break;
#endif
#ifdef CONFIG_KSU_SUSFS_SUS_KSTAT
	case CMD_SUSFS_ADD_SUS_KSTAT:
	case CMD_SUSFS_ADD_SUS_KSTAT_STATICALLY:
		susfs_add_sus_kstat(arg);
		break;
	case CMD_SUSFS_UPDATE_SUS_KSTAT:
		susfs_update_sus_kstat(arg);
		break;
#endif
#ifdef CONFIG_KSU_SUSFS_SPOOF_UNAME
	case CMD_SUSFS_SET_UNAME:
		susfs_set_uname(arg);
		break;
#endif
#ifdef CONFIG_KSU_SUSFS_ENABLE_LOG
	case CMD_SUSFS_ENABLE_LOG:
		susfs_enable_log(arg);
		break;
#endif
#ifdef CONFIG_KSU_SUSFS_SPOOF_CMDLINE_OR_BOOTCONFIG
	case CMD_SUSFS_SET_CMDLINE_OR_BOOTCONFIG:
		susfs_set_cmdline_or_bootconfig(arg);
		break;
#endif
#ifdef CONFIG_KSU_SUSFS_OPEN_REDIRECT
	case CMD_SUSFS_ADD_OPEN_REDIRECT:
		susfs_add_open_redirect(arg);
		break;
#endif
#ifdef CONFIG_KSU_SUSFS_SUS_MAP
	case CMD_SUSFS_ADD_SUS_MAP:
		susfs_add_sus_map(arg);
		break;
#endif
#ifdef CONFIG_KSU_SUSFS_PRIORITY_UID_FILTER
	case CMD_SUSFS_SET_PRIORITY_UID_FILTER:
		susfs_set_priority_uid_filter(arg);
		break;
#endif
	case CMD_SUSFS_ENABLE_AVC_LOG_SPOOFING:
		susfs_set_avc_log_spoofing(arg);
		break;
	case CMD_SUSFS_SHOW_ENABLED_FEATURES:
		susfs_get_enabled_features(arg);
		break;
	case CMD_SUSFS_SHOW_VARIANT:
		susfs_show_variant(arg);
		break;
	case CMD_SUSFS_SHOW_VERSION:
		susfs_show_version(arg);
		break;
	default:
		break;
	}
}
