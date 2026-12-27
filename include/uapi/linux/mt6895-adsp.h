/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_MT6895_ADSP_H
#define _UAPI_LINUX_MT6895_ADSP_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define MT6895_ADSP_MP3		0
#define MT6895_ADSP_AAC_LC	1
#define MT6895_ADSP_MAX_FRAMES	64
#define MT6895_ADSP_MAX_BYTES	(128 * 1024)

/*
 * One independent batch of MPEG-1 Layer III frames or raw AAC-LC access
 * units. Both buffers are userspace pointers. Output is interleaved S16LE
 * stereo, 1152 (MP3) or 1024 (AAC) samples per channel per input frame.
 */
struct mt6895_adsp_decode {
	__aligned_u64 input;
	__aligned_u64 output;
	__u32 bytes;
	__u32 frames;
	__u32 rate;
	__u32 codec;
};

#define MT6895_ADSP_DECODE _IOW('A', 0x90, struct mt6895_adsp_decode)

#endif
