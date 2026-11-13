#
# Copyright (C) 2015 MediaTek Inc.
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License version 2 as
# published by the Free Software Foundation.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
# GNU General Public License for more details.
#

#include $(srctree)/drivers/misc/mediatek/Makefile.custom
# obj-$(CONFIG_MTK_PMIC)        += mt6311.o
obj-$(CONFIG_MTK_PMIC)          += pmic.o pmic_irq.o upmu_common.o\
				pmic_auxadc.o pmic_initial_setting.o\
				fan53555.o rt5735.o mtk_gpuregulator_intf.o\
				da9214.o fan49101.o pmic_chr_type_det.o
ccflags-y += -I$(srctree)/drivers/misc/mediatek/base/power/$(MTK_PLATFORM)
ifeq ($(CONFIG_MTK_PMIC_DVT_SUPPORT),y)
     obj-$(CONFIG_MTK_PMIC)     += pmic_dvt.o
endif

obj-$(CONFIG_MTK_SMART_BATTERY) += battery_meter_hal.o

obj-y += bq25890.o charging_hw_bq25890.o

#bq25890.o charging_hw_bq25890.o      

# Я пытался реализовать функционал bq2589x_dual,
# версия bq2589x_dual от le 1s на гитхабе является не оригинальным драйвером, а скелетом для управления этими микросхемами, даже не реализующим весь их функционал
# версия bq2589x_charge от meizu mx6 возможно была бы получше, но мне не удалось интегрировать этот уёбищный драйвер из-за кучи зависимостей в это ядро.
# итог: наилучшим вариантом будет использование стандартного bq25896 драйвера, с интеграцией в него функционала otg и другой хуйни. Если ты читатель, собираешься воссоздать bq2589x_dual то ты шайтан.