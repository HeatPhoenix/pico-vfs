/*
 * Copyright 2024, Hiroyuki OYAMA
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

/** \file fat.h
 *  \defgroup filesystem_fat filesystem_fat
 *  \ingroup filesystem
 *  \brief FAT file system
 */
#ifdef __cplusplus
extern "C" {
#endif

#include "filesystem/filesystem.h"

// Debug logging for FatFs disk_* shims.
// Default is off because frequent printf() can block stdio (USB CDC) and stall the system.
// Override at compile time with -DFFS_DBG=1 if needed.
#ifndef FFS_DBG
#define FFS_DBG  0
#endif

// Disk I/O shim logging (disk_status/disk_write/disk_ioctl) is extremely noisy.
// Keep it off by default even if FFS_DBG is enabled.
#ifndef FFS_DBG_DISKIO
#define FFS_DBG_DISKIO 0
#endif


/*! \brief Create FAT file system object
 * \ingroup filesystem_fat
 *
 * \return File system object. Returns NULL in case of failure.
 * \retval NULL failed to create file system object.
 */
filesystem_t *filesystem_fat_create();

/*! \brief Release FAT file system object
 * \ingroup filesystem_fat
 *
 * \param fs FAT file system object
 */
void filesystem_fat_free(filesystem_t *fs);

#ifdef __cplusplus
}
#endif
