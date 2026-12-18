/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2020-2021 MediaTek Inc.
 * MT6895 apusys_rv config v1 and midware/2.0 RV wire formats.
 * Preserve the native ARM64 alignment inside mdw_ipi_handshake.
 */

#ifndef _MT6895_APU_FW_H
#define _MT6895_APU_FW_H

#include <uapi/linux/mtk_apusys.h>

struct apu_ipi_config {
	u64 in_buf_da;
	u64 out_buf_da;
} __packed;

struct vpu_init_info {
	u32 vpu_num;
	u32 cfg_addr;
	u32 cfg_size;
	u32 algo_info_ptr[3 * 2];
	u32 rst_vec[3];
	u32 dmem_addr[3];
	u32 imem_addr[3];
	u32 iram_addr[3];
	u32 cmd_addr[3];
	u32 log_addr[3];
	u32 log_size[3];
} __packed;

struct apusys_chip_data {
	u32 s_code;
	u32 b_code;
	u32 r_code;
	u32 a_code;
} __packed;

struct logger_init_info {
	u32 iova;
	u32 iova_h;
} __packed;

struct reviser_init_info {
	u32 boundary;
	u64 dram[32];
} __packed;

struct mvpu_preempt_data {
	u32 itcm_buffer_core_0[5];
	u32 l1_buffer_core_0[5];
	u32 itcm_buffer_core_1[5];
	u32 l1_buffer_core_1[5];
} __packed;

enum user_config {
	eAPU_IPI_CONFIG = 0x0,
	eVPU_INIT_INFO,
	eAPUSYS_CHIP_DATA,
	eLOGGER_INIT_INFO,
	eREVISER_INIT_INFO,
	eMVPU_PREEMPT_DATA,
	eUSER_CONFIG_MAX
};

struct config_v1_entry_table {
	u32 user_entry[eUSER_CONFIG_MAX];
} __packed;

struct config_v1 {
	/* header begin */
	u32 header_magic;
	u32 header_rev;
	u32 entry_offset;
	u32 config_size;
	/* header end */
	/* do not add new member before this line */

	/* system related config begin */
	u32 ramdump_offset;
	u32 ramdump_type;
	u32 ramdump_module;
	u64 time_offset;
	/* system related config end */

	/* entry table */
	u8 entry_tbl[sizeof(struct config_v1_entry_table)];

	/* user data payload begin */
	u8 user0_data[sizeof(struct apu_ipi_config)];
	u8 user1_data[sizeof(struct vpu_init_info)];
	u8 user2_data[sizeof(struct apusys_chip_data)];
	u8 user3_data[sizeof(struct logger_init_info)];
	u8 user4_data[sizeof(struct reviser_init_info)];
	u8 user5_data[sizeof(struct mvpu_preempt_data)];
	/* user data payload end */
} __packed;


enum {
	APU_IPI_INIT = 0,
	APU_IPI_NS_SERVICE,
	APU_IPI_DEEP_IDLE,
	APU_IPI_CTRL_RPMSG,
	APU_IPI_MIDDLEWARE,
	APU_IPI_REVISER_RPMSG,
	APU_IPI_PWR_TX,	// cmd direction from ap to up
	APU_IPI_PWR_RX, // cmd direction from up to ap
	APU_IPI_MDLA_TX,
	APU_IPI_MDLA_RX,
	APU_IPI_TIMESYNC,
	APU_IPI_EDMA_TX,
	APU_IPI_MNOC_TX,
	APU_IPI_MVPU_TX,
	APU_IPI_MVPU_RX,
	APU_IPI_LOG_LEVEL,
	APU_IPI_MAX,
};

/* mdw queue cmd type */
enum {
	MDW_IPI_NONE,
	MDW_IPI_APU_CMD,
	MDW_IPI_HANDSHAKE,
	MDW_IPI_PARAM,
	MDW_IPI_MAX = 0x20,
};

enum {
	MDW_IPI_HANDSHAKE_BASIC_INFO,
	MDW_IPI_HANDSHAKE_DEV_NUM,
	MDW_IPI_HANDSHAKE_TASK_NUM,
	MDW_IPI_HANDSHAKE_MEM_INFO,
};

enum {
	MDW_IPI_MSG_STATUS_OK,
	MDW_IPI_MSG_STATUS_BUSY,
	MDW_IPI_MSG_STATUS_ERR,
	MDW_IPI_MSG_STATUS_TIMEOUT,
};

struct mdw_ipi_ucmd {
	u32 dev_type;
	u32 dev_idx;
	u64 iova;
	u32 size;
};

struct mdw_ipi_apu_cmd {
	u64 start_ts_ns; // cmd time
	u64 iova;
	u32 size;
} __packed;

struct mdw_ipi_handshake {
	u32 h_id;
	union {
		struct {
			u64 magic;
			u32 version;
			u64 dev_bmp;
			u64 mem_bmp;
			u64 stat_iova;
			u32 stat_size;
		} basic;
		struct {
			u32 type;
			u32 num;
			u8 meta[MDW_DEV_META_SIZE];
		} dev;
		struct {
			u32 type;
			u64 start;
			u32 size;
		} mem;
		struct {
			u32 type;
			u32 norm_task_num;
			u32 deadline_task_num;
		} task;
	};
};

struct mdw_ipi_param {
	u32 type;
	u32 dir;
	u32 value;
};

struct mdw_stat {
	u32 task_num[8][3];
	u32 task_loading[8][3][2];
} __packed;

struct mdw_ipi_msg {
	u64 sync_id;
	u32 id; //ipi id
	s32 ret;
	union {
		struct mdw_ipi_apu_cmd c;
		struct mdw_ipi_handshake h;
		struct mdw_ipi_param p;
		struct mdw_ipi_ucmd u;
	};
} __packed;

struct mdw_rv_msg_cmd {
	/* ids */
	u64 session_id;
	u64 cmd_id;
	u32 pid;
	u32 tgid;
	/* params */
	u32 priority;
	u32 hardlimit;
	u32 softlimit;
	u32 power_save;
	u32 power_plcy;
	u32 power_dtime;
	u32 app_type;
	u32 num_subcmds;
	u32 subcmds_offset;
	u32 num_cmdbufs;
	u32 cmdbuf_infos_offset;
	u32 adj_matrix_offset;
	u32 exec_infos_offset;
} __packed;

struct mdw_rv_msg_sc {
	/* params */
	u32 type;
	u32 suggest_time;
	u32 vlm_usage;
	u32 vlm_ctx_id;
	u32 vlm_force;
	u32 boost;
	u32 turbo_boost;
	u32 min_boost;
	u32 max_boost;
	u32 hse_en;
	u32 driver_time;
	u32 ip_time;
	u32 bw;
	u32 pack_id;
	/* cmdbufs info */
	u32 cmdbuf_start_idx;
	u32 num_cmdbufs;
} __packed;

struct mdw_rv_msg_cb {
	u64 device_va;
	u32 size;
} __packed;

static_assert(sizeof(struct mdw_ipi_msg) == 72);
static_assert(sizeof(struct mdw_rv_msg_cmd) == 76);
static_assert(sizeof(struct mdw_rv_msg_sc) == 64);
static_assert(sizeof(struct mdw_rv_msg_cb) == 12);

#endif
