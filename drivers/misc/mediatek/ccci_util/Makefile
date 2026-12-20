# SPDX-License-Identifier: GPL-2.0
# CCCI utility library (mainline port, built-in)
include $(srctree)/drivers/misc/mediatek/ccci-include/ccci.mk

obj-$(CONFIG_MTK_CCCI_MAINLINE) += ccci_util_lib.o
ccci_util_lib-y := ccci_util_lib_fo.o ccci_util_lib_load_img.o \
	ccci_util_lib_sys.o ccci_private_log.o ccci_util_lib_time.o \
	ccci_util_lib_main.o ccci_util_ld_md_errno.o ccci_util_broadcast.o \
	ccci_util_sib.o ccci_util_lib_reserved_mem.o ccci_util_md_rat.o
