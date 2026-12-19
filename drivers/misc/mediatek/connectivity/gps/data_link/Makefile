# SPDX-License-Identifier: GPL-2.0
GPS_PLATFORM := v050
GPS_SRC_FOLDER := $(srctree)/drivers/misc/mediatek/connectivity/gps/data_link
CONNINFRA_SRC_FOLDER := $(srctree)/drivers/misc/mediatek/connectivity/conninfra

ccflags-y += -DMTK_GENERIC_HAL
ccflags-y += -DMTK_WCN_REMOVE_KERNEL_MODULE
ccflags-y += -DGPS_DL_HAS_CONNINFRA_DRV=1

ccflags-y += -I$(GPS_SRC_FOLDER)/plat/$(GPS_PLATFORM)
ccflags-y += -I$(GPS_SRC_FOLDER)/plat/$(GPS_PLATFORM)/inc
ccflags-y += -I$(GPS_SRC_FOLDER)/plat/$(GPS_PLATFORM)/hw/inc

ccflags-y += -I$(CONNINFRA_SRC_FOLDER)/include
ccflags-y += -I$(CONNINFRA_SRC_FOLDER)/debug_utility/metlog

ccflags-y += -I$(GPS_SRC_FOLDER)/inc
ccflags-y += -I$(GPS_SRC_FOLDER)/linux/inc
ccflags-y += -I$(GPS_SRC_FOLDER)/link/inc
ccflags-y += -I$(GPS_SRC_FOLDER)/lib/inc
ccflags-y += -I$(GPS_SRC_FOLDER)/hal/inc
ccflags-y += -I$(GPS_SRC_FOLDER)/hw/inc

obj-y += gps_dl_context.o
obj-y += gps_dl_module.o
obj-y += lib/gps_dl_dma_buf.o
obj-y += lib/gps_dl_lib_misc.o
obj-y += lib/gps_dl_hist_rec.o
obj-y += lib/gps_dl_hist_rec2.o
obj-y += lib/gps_dl_time_tick.o
obj-y += lib/gps_dl_name_list.o

obj-y += hw/gps_dl_hw_conn_infra.o
obj-y += hw/gps_dl_hw_semaphore.o
obj-y += hw/gps_dl_hw_bgf.o
obj-y += hw/gps_dl_hw_gps.o
obj-y += hw/gps_dl_hw_power_ctrl.o
obj-y += hw/gps_dl_hw_usrt_apb.o
obj-y += hw/gps_dl_hw_util.o

obj-y += hal/gps_dl_hal.o
obj-y += hal/gps_dl_hal_util.o
obj-y += hal/gps_dsp_fsm.o
obj-y += hal/gps_dl_power_ctrl.o
obj-y += hal/gps_dl_isr.o
obj-y += hal/gps_dl_dma.o
obj-y += hal/gps_dl_mcub.o
obj-y += hal/gps_dl_zbus.o
obj-y += hal/gps_dl_conn_infra.o
obj-y += hal/gps_dl_hal_met2_0.o

obj-y += link/gps_dl_link_event_proc.o
obj-y += link/gps_dl_link_hal_ctrl.o
obj-y += link/gps_dl_link_irq_ctrl.o
obj-y += link/gps_dl_link_state.o
obj-y += link/gps_dl_link_sync.o
obj-y += link/gps_dl_link_util.o
obj-y += link/gps_dl_subsys_reset.o
obj-y += gps_each_link.o

obj-y += linux/gps_data_link_devices.o
obj-y += linux/gps_each_device.o
obj-y += linux/gps_dl_linux.o
obj-y += linux/gps_dl_linux_plat_drv.o
obj-y += linux/gps_dl_linux_reserved_mem.o
obj-y += linux/gps_dl_emi.o
obj-y += linux/gps_dl_ctrld.o
obj-y += linux/gps_dl_procfs.o
obj-y += linux/gps_dl_osal.o

obj-y += plat/$(GPS_PLATFORM)/gps_dl_hw_dep_bgf.o
obj-y += plat/$(GPS_PLATFORM)/gps_dl_hw_dep_gps.o
obj-y += plat/$(GPS_PLATFORM)/gps_dl_hw_dep_debug.o
obj-y += plat/$(GPS_PLATFORM)/gps_dl_hw_dep_met2_0.o
