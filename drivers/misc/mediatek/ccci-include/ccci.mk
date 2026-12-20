# SPDX-License-Identifier: GPL-2.0
ccflags-y += -I$(srctree)/drivers/misc/mediatek/ccci-include \
	-I$(srctree)/drivers/misc/mediatek/ccci-include/rps \
	-I$(srctree)/drivers/misc/mediatek/ccci_util \
	-I$(srctree)/drivers/misc/mediatek/ccmni \
	-I$(srctree)/drivers/misc/mediatek/eccci \
	-I$(srctree)/drivers/misc/mediatek/eccci/inc \
	-I$(srctree)/drivers/misc/mediatek/eccci/platform \
	-I$(srctree)/drivers/misc/mediatek/eccci/hif \
	-I$(srctree)/drivers/misc/mediatek/eccci/port \
	-I$(srctree)/drivers/misc/mediatek/eccci/fsm \
	-I$(srctree)/drivers/misc/mediatek/eccci/udc \
	-I$(srctree)/drivers/misc/mediatek/eccci/udc/udc_lib_inc

# Match the interfaces selected by the vendor CCCI and CCMNI drivers.
ccflags-y += -DCCCI_KMODULE_ENABLE
ccflags-y += -DCCCI_CCMNI_MODULE
ccflags-y += -DMET_USER_EVENT_SUPPORT
ccflags-y += -DCONFIG_MTK_ECCCI_DRIVER
ccflags-y += -DCONFIG_MTK_ECCCI_CLDMA
ccflags-y += -DCONFIG_MTK_NET_CCMNI
ccflags-y += -DCONFIG_MTK_CCCI_DEVICES
