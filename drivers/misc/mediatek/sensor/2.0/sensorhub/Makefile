# SPDX-License-Identifier: GPL-2.0
ccflags-y += -I$(srctree)/drivers/misc/mediatek/sensor/2.0/core
ccflags-y += -I$(srctree)/drivers/misc/mediatek/sensor/2.0/sensorhub
ccflags-y += -I$(srctree)/drivers/misc/mediatek/scp/include

obj-$(CONFIG_MTK_SENSORHUB) += sensorhub.o

sensorhub-objs += tiny_crc8.o
sensorhub-objs += ready.o
sensorhub-objs += ipi_comm.o elliptic-ipi.o
sensorhub-objs += sensor_comm.o
sensorhub-objs += sensor_list.o
sensorhub-objs += share_memory.o
sensorhub-objs += timesync.o
sensorhub-objs += sensorhub_main.o
sensorhub-objs += sensorhub_iio.o
sensorhub-objs += sensorhub_hf.o
sensorhub-$(CONFIG_XIAOMI_RUBENS) += rubens-elliptic.o
