/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __KSU_H_SUSFS
#define __KSU_H_SUSFS

#include <linux/types.h>

#ifdef CONFIG_KSU_SUSFS
#include <linux/susfs.h>

void ksu_susfs_init(void);
void ksu_susfs_cache_sid(void);
void ksu_susfs_boot_completed(void);
void ksu_susfs_packages_changed(void);
void ksu_susfs_handle_setresuid(uid_t old_uid, uid_t new_uid);
void ksu_susfs_handle_cmd(unsigned int cmd, void __user **arg);
#else
static inline void ksu_susfs_init(void) {}
static inline void ksu_susfs_cache_sid(void) {}
static inline void ksu_susfs_boot_completed(void) {}
static inline void ksu_susfs_packages_changed(void) {}
static inline void ksu_susfs_handle_setresuid(uid_t old_uid, uid_t new_uid) {}
#endif

#endif
