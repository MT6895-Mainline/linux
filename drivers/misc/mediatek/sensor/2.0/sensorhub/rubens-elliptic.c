// SPDX-License-Identifier: GPL-2.0
/*
 * Rubens Elliptic engine diagnostics. The fixed-size version reply fits in
 * the MT6895 inline mailbox. No audio route, debug DRAM or calibration writes.
 * Protocol: Xiaomi drivers/misc/mediatek/elliptic/io_modules/mtk and
 * elliptic_trigger_version_msg() in elliptic_mixer_controls.c.
 */
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/seq_file.h>
#include <linux/unaligned.h>

#include "ipi_comm.h"
#include "elliptic-ipi.h"
#include "rubens-elliptic.h"

#define ELLIPTIC_OUT		39
#define ELLIPTIC_SET_PARAMS	2
#define ELLIPTIC_GET_VERSION	9
#define ELLIPTIC_VERSION	12

static const atomic_t *hub_ready;
static DEFINE_MUTEX(version_lock);
static DECLARE_COMPLETION(version_done);
static DEFINE_SPINLOCK(reply_lock);
static u32 version[4];
static int reply_status = -ENODEV;

void rubens_elliptic_receive(const void *data, unsigned int len)
{
	const u8 *buf = data;
	unsigned long flags;
	int i;

	/* The reply header contains a parameter id, counter and byte count. */
	if (len < 8 || get_unaligned_le32(buf) != ELLIPTIC_VERSION)
		return;

	spin_lock_irqsave(&reply_lock, flags);
	if (reply_status == -EINPROGRESS) {
		reply_status = -EBADMSG;
		if (get_unaligned_le16(buf + 6) == sizeof(version) &&
		    len >= 8 + sizeof(version)) {
			for (i = 0; i < ARRAY_SIZE(version); i++)
				version[i] = get_unaligned_le32(buf + 8 + i * 4);
			reply_status = 0;
		}
		complete(&version_done);
	}
	spin_unlock_irqrestore(&reply_lock, flags);
}

void rubens_elliptic_reset(void)
{
	guard(spinlock_irq)(&reply_lock);
	if (reply_status == -EINPROGRESS)
		complete(&version_done);
	reply_status = -ENODEV;
}

static int elliptic_version_show(struct seq_file *s, void *unused)
{
	/* 40 bytes: command, payload size in bytes and three parameter words. */
	u32 cmd[10] = { ELLIPTIC_SET_PARAMS, 12, ELLIPTIC_GET_VERSION };
	long ret;

	guard(mutex)(&version_lock);
	scoped_guard(spinlock_irq, &reply_lock) {
		if (!atomic_read(hub_ready) || !elliptic_ipi_ready())
			return -ENODEV;
		reinit_completion(&version_done);
		reply_status = -EINPROGRESS;
	}

	ret = ipi_comm_noack(ELLIPTIC_OUT, (u8 *)cmd, sizeof(cmd));
	if (!ret) {
		ret = wait_for_completion_interruptible_timeout(&version_done,
							   msecs_to_jiffies(500));
		if (!ret)
			ret = -ETIMEDOUT;
	}
	scoped_guard(spinlock_irq, &reply_lock) {
		if (ret > 0)
			ret = reply_status;
		reply_status = -ENODEV;
	}
	if (ret)
		return ret;

	seq_printf(s, "%u.%u.%u.%u\n", version[0], version[1], version[2], version[3]);
	return 0;
}

void rubens_elliptic_init(struct device *dev, const atomic_t *ready)
{
	if (!of_machine_is_compatible("xiaomi,rubens"))
		return;

	hub_ready = ready;
	debugfs_create_devm_seqfile(dev, "rubens_elliptic_version", NULL,
				    elliptic_version_show);
}
