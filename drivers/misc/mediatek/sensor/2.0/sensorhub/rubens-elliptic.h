/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _RUBENS_ELLIPTIC_H_
#define _RUBENS_ELLIPTIC_H_

#include <linux/device.h>

#if IS_ENABLED(CONFIG_XIAOMI_RUBENS)
void rubens_elliptic_receive(const void *data, unsigned int len);
void rubens_elliptic_init(struct device *dev, const atomic_t *ready);
void rubens_elliptic_reset(void);
#else
static inline void rubens_elliptic_receive(const void *data, unsigned int len) {}
static inline void rubens_elliptic_init(struct device *dev, const atomic_t *ready) {}
static inline void rubens_elliptic_reset(void) {}
#endif
#endif
