// SPDX-License-Identifier: BSD-3-Clause

#ifndef __IMX219_CMOS_EX_H__
#define __IMX219_CMOS_EX_H__
#ifdef ARCH_CV182X
#include <linux/cvi_vip_cif.h>
#include <linux/cvi_vip_snsr.h>
#include "cvi_type.h"
#else
#include <linux/cvi_type.h>
#endif
#include "cvi_sns_ctrl.h"
enum imx219_linear_regs_e { IMX219_EXP_H, IMX219_EXP_L, IMX219_AGAIN,
	IMX219_DGAIN_H, IMX219_DGAIN_L, IMX219_VTS_H, IMX219_VTS_L, IMX219_REGS_NUM };
typedef enum { IMX219_MODE_1080P30 = 0, IMX219_MODE_NUM } IMX219_MODE_E;
typedef struct _IMX219_MODE_S { ISP_WDR_SIZE_S astImg[2]; CVI_FLOAT f32MaxFps;
	CVI_FLOAT f32MinFps; CVI_U32 u32HtsDef; CVI_U32 u32VtsDef;
	SNS_ATTR_S stExp[2]; SNS_ATTR_LARGE_S stAgain[2]; SNS_ATTR_LARGE_S stDgain[2]; char name[64]; } IMX219_MODE_S;
extern ISP_SNS_STATE_S *g_pastImx219[VI_MAX_PIPE_NUM];
extern ISP_SNS_COMMBUS_U g_aunImx219_BusInfo[];
extern CVI_U8 imx219_i2c_addr;
extern void imx219_init(VI_PIPE); extern void imx219_exit(VI_PIPE);
extern void imx219_standby(VI_PIPE); extern void imx219_restart(VI_PIPE);
extern int imx219_write_register(VI_PIPE, int, int); extern int imx219_read_register(VI_PIPE, int);
extern void imx219_mirror_flip(VI_PIPE, ISP_SNS_MIRRORFLIP_TYPE_E); extern int imx219_probe(VI_PIPE);
#endif
