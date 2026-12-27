/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_SOC_MEDIATEK_MT6895_APU_H
#define _LINUX_SOC_MEDIATEK_MT6895_APU_H

struct device;

/* Only between RPC power-ready and firmware's power-down acknowledgement. */
int mt6895_apu_iommu_get(struct device *client);
void mt6895_apu_iommu_put(struct device *client);

#endif
