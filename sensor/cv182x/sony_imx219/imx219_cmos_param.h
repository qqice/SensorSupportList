// SPDX-License-Identifier: BSD-3-Clause

#ifndef __IMX219_CMOS_PARAM_H__
#define __IMX219_CMOS_PARAM_H__
#include "imx219_cmos_ex.h"
/* No sensor-specific calibration is supplied: these are bring-up defaults only. */
static const IMX219_MODE_S g_astImx219_mode[IMX219_MODE_NUM] = {
 [IMX219_MODE_1080P30] = { .name="1920x1080p30-raw10", .astImg[0]={.stSnsSize={1920,1080},.stWndRect={0,0,1920,1080},.stMaxSize={1920,1080}},
 .f32MaxFps=30.0, .f32MinFps=0.807, .u32HtsDef=3448, .u32VtsDef=1763,
 .stExp[0]={.u16Min=4,.u16Max=1759,.u16Def=400,.u16Step=1},
 .stAgain[0]={.u32Min=1024,.u32Max=10922,.u32Def=1024,.u32Step=1},
 .stDgain[0]={.u32Min=1024,.u32Max=16380,.u32Def=1024,.u32Step=4} } };
/* Generic defaults; board wiring is supplied through pfnPatchRxAttr. */
static struct combo_dev_attr_s imx219_rx_attr = { .input_mode=INPUT_MODE_MIPI, .mac_clk=RX_MAC_CLK_400M,
 .mipi_attr={.raw_data_type=RAW_DATA_10BIT,.lane_id={0,1,2,-1,-1},.pn_swap={0,0,0,0,0},.wdr_mode=CVI_MIPI_WDR_MODE_NONE,.dphy={.enable=1,.hs_settle=8}},
 .mclk={.cam=0,.freq=CAMPLL_FREQ_24M},.devno=0 };
static ISP_CMOS_BLACK_LEVEL_S g_stImx219Blc = { .bUpdate=CVI_TRUE, .blcAttr={.Enable=0,.enOpType=OP_TYPE_AUTO} };
#endif
