/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

#ifndef _UAPI_LINUX_MTK_APUSYS_H
#define _UAPI_LINUX_MTK_APUSYS_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define APUSYS_MAGICNO 'A'

enum mdw_hs_ioctl_op {
	MDW_HS_IOCTL_OP_BASIC,
	MDW_HS_IOCTL_OP_DEV,
	MDW_HS_IOCTL_OP_MEM,
};

struct mdw_hs_in {
	__u32 op; /* enum mdw_hs_ioctl_op */
	__aligned_u64 flags;
	union {
		struct {
			__u32 type;
		} dev;
		struct {
			__u32 type;
		} mem;
	};
};

#define MDW_DEV_META_SIZE (32)

struct mdw_hs_out {
	union {
		struct {
			__aligned_u64 version;
			__aligned_u64 dev_bitmask;
			__aligned_u64 mem_bitmask;
			__aligned_u64 flags;
			__u32 meta_size;
			__u32 reserved;
		} basic;

		struct {
			__u32 type;
			__u32 num;
			char meta[MDW_DEV_META_SIZE];
		} dev;

		struct {
			__u32 type;
			__u32 reserved;
			__aligned_u64 start;
			__u32 size;
		} mem;
	};
};

union mdw_hs_args {
	struct mdw_hs_in in;
	struct mdw_hs_out out;
};

#define APU_MDW_IOCTL_HANDSHAKE \
	_IOWR(APUSYS_MAGICNO, 32, union mdw_hs_args)

enum mdw_mem_ioctl_op {
	MDW_MEM_IOCTL_ALLOC,
	MDW_MEM_IOCTL_FREE,
	MDW_MEM_IOCTL_MAP,
	MDW_MEM_IOCTL_UNMAP,
	MDW_MEM_IOCTL_FLUSH,
	MDW_MEM_IOCTL_INVALIDATE,
};

enum mdw_mem_flag {
	MDW_MEM_FLAG_CACHEABLE = 0,
	MDW_MEM_FLAG_32BIT = 1,
	MDW_MEM_FLAG_HIGHADDR = 2,
};
#define F_MDW_MEM_CACHEABLE (1ULL << MDW_MEM_FLAG_CACHEABLE)
#define F_MDW_MEM_32BIT (1ULL << MDW_MEM_FLAG_32BIT)
#define F_MDW_MEM_HIGHADDR (1ULL << MDW_MEM_FLAG_HIGHADDR)

enum mdw_mem_type {
	MDW_MEM_TYPE_MAIN,
	MDW_MEM_TYPE_VLM,
	MDW_MEM_TYPE_LOCAL,
	MDW_MEM_TYPE_SYSTEM,
	MDW_MEM_TYPE_SYSTEM_ISP,
	MDW_MEM_TYPE_SYSTEM_APU,

	MDW_MEM_TYPE_MAX,
};

struct mdw_mem_in {
	__u32 op; /* enum mdw_mem_ioctl_op */
	__aligned_u64 flags;
	union {
		/* alloc */
		struct {
			__u32 type; /* enum mdw_mem_type */
			__u32 size;
			__u32 align;
			__aligned_u64 flags;
		} alloc;
		struct {
			__aligned_u64 handle;
		} free;

		/* map */
		struct {
			__aligned_u64 handle;
			__u32 size;
		} map;
		struct {
			__aligned_u64 handle;
		} unmap;

		/* cache operation */
		struct {
			__aligned_u64 handle;
			__u32 offset;
			__u32 size;
		} flush;
		struct {
			__aligned_u64 handle;
			__u32 offset;
			__u32 size;
		} invalidate;
	};
};

struct mdw_mem_out {
	union {
		struct {
			__aligned_u64 handle;
		} alloc;
		struct {
			__u32 type;
			__aligned_u64 device_va;
		} map;
		struct {
			__aligned_u64 device_va;
			__u32 size;
		} import;
	};
};

union mdw_mem_args {
	struct mdw_mem_in in;
	struct mdw_mem_out out;
};
#define APU_MDW_IOCTL_MEM \
	_IOWR(APUSYS_MAGICNO, 33, union mdw_mem_args)

enum mdw_cmd_ioctl_op {
	MDW_CMD_IOCTL_RUN,
};

enum {
	/* cmdbuf copy in before execution and copy out after execution */
	MDW_CB_BIDIRECTIONAL,
	/* cmdbuf copy in before execution */
	MDW_CB_IN,
	/* cmdbuf copy out after execution */
	MDW_CB_OUT,
};

struct mdw_subcmd_exec_info {
	__u32 driver_time;
	__u32 ip_time;
	__u32 ip_start_ts;
	__u32 ip_end_ts;
	__u32 bw;
	__u32 boost;
	__u32 tcm_usage;
	__s32 ret;
};

struct mdw_cmd_exec_info {
	__aligned_u64 sc_rets;
	__aligned_s64 ret;
	__aligned_u64 total_us;
	__aligned_u64 reserved;
};

struct mdw_subcmd_cmdbuf {
	__aligned_u64 handle;
	__u32 size;
	__u32 align;
	__u32 direction;
};

struct mdw_subcmd_info {
	__u32 type;
	__u32 suggest_time;
	__u32 vlm_usage;
	__u32 vlm_ctx_id;
	__u32 vlm_force;
	__u32 boost;
	__u32 turbo_boost;
	__u32 min_boost;
	__u32 max_boost;
	__u32 hse_en;
	__u32 pack_id;
	__u32 driver_time;
	__u32 ip_time;
	__u32 bw;

	/* cmdbufs */
	__u32 num_cmdbufs;
	__aligned_u64 cmdbufs;
};

struct mdw_cmd_in {
	__u32 op; /* enum mdw_cmd_ioctl_op */
	union {
		struct {
			__aligned_u64 usr_id;
			__aligned_u64 uid;
			__u32 priority;
			__u32 hardlimit;
			__u32 softlimit;
			__u32 power_save;
			__u32 power_plcy;
			__u32 power_dtime;
			__u32 app_type;
			__u32 flags;
			__u32 num_subcmds;
			__aligned_u64 subcmd_infos;
			__aligned_u64 adj_matrix;
			__aligned_u64 fence;
			__aligned_u64 exec_infos;
		} exec;
	};
};

struct mdw_cmd_out {
	union {
		struct {
			__aligned_u64 id;
			__aligned_u64 fence;
		} exec;
	};
};

union mdw_cmd_args {
	struct mdw_cmd_in in;
	struct mdw_cmd_out out;
};

#define APU_MDW_IOCTL_CMD \
	_IOWR(APUSYS_MAGICNO, 34, union mdw_cmd_args)

enum mdw_util_ioctl_op {
	MDW_UTIL_IOCTL_SETPOWER,
	MDW_UTIL_IOCTL_UCMD,
};

struct mdw_util_in {
	__u32 op; /* enum mdw_util_ioctl_op */
	union {
		struct {
			__u32 dev_type;
			__u32 core_idx;
			__u32 boost;
			__aligned_u64 reserve;
		} power;
		struct {
			__u32 dev_type;
			__u32 size;
			__aligned_u64 handle;
		} ucmd;
	};
};

union mdw_util_args {
	struct mdw_util_in in;
};

#define APU_MDW_IOCTL_UTIL \
	_IOWR(APUSYS_MAGICNO, 35, union mdw_util_args)

#endif
