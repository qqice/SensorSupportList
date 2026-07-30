// SPDX-License-Identifier: BSD-3-Clause

#include "cvi_ae.h"
#include "cvi_ae_comm.h"
#include "cvi_awb.h"
#include "cvi_awb_comm.h"
#include "cvi_comm_sns.h"
#include "cvi_debug.h"
#include "cvi_isp.h"
#include "cvi_sns_ctrl.h"
#include "imx219_cmos_ex.h"
#include "imx219_cmos_param.h"
#include <errno.h>
#include <stdlib.h>
#include <string.h>

#define IMX219_ID 0x0219
#define IMX219_VTS_30 1763
#define IMX219_MIN_FPS (1763.0 * 30.0 / 65535.0)
#define IMX219_GET_CTX(pipe, ctx) ((ctx) = g_pastImx219[(pipe)])

ISP_SNS_STATE_S *g_pastImx219[VI_MAX_PIPE_NUM] = {CVI_NULL};
ISP_SNS_COMMBUS_U g_aunImx219_BusInfo[VI_MAX_PIPE_NUM] = {
    [0] = {.s8I2cDev = 4}, [1 ... VI_MAX_PIPE_NUM - 1] = {.s8I2cDev = -1}};
static CVI_U32 g_init_exp[VI_MAX_PIPE_NUM];
static CVI_U32 g_lines_per_500ms[VI_MAX_PIPE_NUM];

static CVI_S32 imx219_get_wdr_size(VI_PIPE pipe, ISP_SNS_ISP_INFO_S *cfg) {
  ISP_SNS_STATE_S *state;
  CMOS_CHECK_POINTER(cfg);
  IMX219_GET_CTX(pipe, state);
  CMOS_CHECK_POINTER(state);
  cfg->frm_num = 1;
  memcpy(&cfg->img_size[0], &g_astImx219_mode[state->u8ImgMode].astImg[0],
         sizeof(ISP_WDR_SIZE_S));
  return CVI_SUCCESS;
}

static CVI_U32 imx219_cmp_wdr_size(const ISP_SNS_ISP_INFO_S *a,
                                   const ISP_SNS_ISP_INFO_S *b) {
  if (a->frm_num != b->frm_num)
    return 1;
  return memcmp(a->img_size, b->img_size, sizeof(a->img_size)) != 0;
}

static CVI_S32 imx219_get_ae_default(VI_PIPE pipe, AE_SENSOR_DEFAULT_S *d) {
  ISP_SNS_STATE_S *state;
  CMOS_CHECK_POINTER(d);
  IMX219_GET_CTX(pipe, state);
  CMOS_CHECK_POINTER(state);
  memset(d, 0, sizeof(*d));
  d->u32FullLinesStd = state->u32FLStd;
  d->u32FullLinesMax = 65535;
  d->u32HmaxTimes = 1000000 / (state->u32FLStd * 30);
  d->u32LinesPer500ms =
      g_lines_per_500ms[pipe] ? g_lines_per_500ms[pipe] : state->u32FLStd * 15;
  d->f32Fps = 30.0;
  d->f32MinFps = IMX219_MIN_FPS;
  d->stIntTimeAccu.enAccuType = AE_ACCURACY_LINEAR;
  d->stIntTimeAccu.f32Accuracy = 1.0;
  d->stAgainAccu.enAccuType = AE_ACCURACY_TABLE;
  d->stAgainAccu.f32Accuracy = 1.0;
  d->stDgainAccu.enAccuType = AE_ACCURACY_TABLE;
  d->stDgainAccu.f32Accuracy = 1.0;
  d->u32MinAgain = d->u32MinAgainTarget = 1024;
  d->u32MaxAgain = d->u32MaxAgainTarget = 10922;
  d->u32MinDgain = d->u32MinDgainTarget = 1024;
  d->u32MaxDgain = d->u32MaxDgainTarget = 16380;
  d->u32MinIntTime = d->u32MinIntTimeTarget = 4;
  d->u32MaxIntTime = d->u32MaxIntTimeTarget = state->u32FLStd - 4;
  d->u32InitExposure = g_init_exp[pipe] ? g_init_exp[pipe] : 400;
  return CVI_SUCCESS;
}

static CVI_S32 imx219_fps_set(VI_PIPE pipe, CVI_FLOAT fps,
                              AE_SENSOR_DEFAULT_S *d) {
  ISP_SNS_STATE_S *state;
  CVI_U32 vts;
  CMOS_CHECK_POINTER(d);
  IMX219_GET_CTX(pipe, state);
  CMOS_CHECK_POINTER(state);
  if (fps <= 0.0 || fps > 30.0 || fps < IMX219_MIN_FPS)
    return CVI_FAILURE;
  vts = (CVI_U32)(IMX219_VTS_30 * 30.0 / fps);
  if (vts < IMX219_VTS_30)
    vts = IMX219_VTS_30;
  if (vts > 65535)
    vts = 65535;
  state->u32FLStd = state->au32FL[0] = vts;
  state->astSyncInfo[0].snsCfg.astI2cData[IMX219_VTS_H].u32Data = vts >> 8;
  state->astSyncInfo[0].snsCfg.astI2cData[IMX219_VTS_L].u32Data = vts & 0xff;
  d->f32Fps = fps;
  d->u32FullLinesStd = d->u32FullLines = vts;
  d->u32MaxIntTime = d->u32MaxIntTimeTarget = vts - 4;
  d->u32MinIntTime = d->u32MinIntTimeTarget = 4;
  d->u32LinesPer500ms = vts * fps / 2;
  d->u32HmaxTimes = 1000000 / (vts * fps);
  return CVI_SUCCESS;
}

static CVI_S32 imx219_inttime_update(VI_PIPE pipe, CVI_U32 *time) {
  ISP_SNS_STATE_S *state;
  CMOS_CHECK_POINTER(time);
  IMX219_GET_CTX(pipe, state);
  CMOS_CHECK_POINTER(state);
  if (time[0] < 4)
    time[0] = 4;
  if (time[0] > state->au32FL[0] - 4)
    time[0] = state->au32FL[0] - 4;
  state->astSyncInfo[0].snsCfg.astI2cData[IMX219_EXP_H].u32Data = time[0] >> 8;
  state->astSyncInfo[0].snsCfg.astI2cData[IMX219_EXP_L].u32Data =
      time[0] & 0xff;
  return CVI_SUCCESS;
}

static CVI_S32 imx219_again_calc(VI_PIPE pipe, CVI_U32 *gain, CVI_U32 *code) {
  CVI_U32 c, best = 0, quantized = 1024;
  (void)pipe;
  CMOS_CHECK_POINTER(gain);
  CMOS_CHECK_POINTER(code);
  if (gain[0] < 1024)
    gain[0] = 1024;
  if (gain[0] > 10922)
    gain[0] = 10922;
  for (c = 0; c <= 232; c++) {
    CVI_U32 q = 262144 / (256 - c);
    if (q <= gain[0] && q >= quantized) {
      best = c;
      quantized = q;
    }
  }
  if (gain[0] == 10922) {
    best = 232;
    quantized = 10922;
  }
  code[0] = best;
  gain[0] = quantized;
  return CVI_SUCCESS;
}

static CVI_S32 imx219_dgain_calc(VI_PIPE pipe, CVI_U32 *gain, CVI_U32 *code) {
  (void)pipe;
  CMOS_CHECK_POINTER(gain);
  CMOS_CHECK_POINTER(code);
  if (gain[0] < 1024)
    gain[0] = 1024;
  if (gain[0] > 16380)
    gain[0] = 16380;
  code[0] = gain[0] / 4;
  if (code[0] < 0x100)
    code[0] = 0x100;
  if (code[0] > 0xfff)
    code[0] = 0xfff;
  gain[0] = code[0] * 4;
  return CVI_SUCCESS;
}

static CVI_S32 imx219_gains_update(VI_PIPE pipe, CVI_U32 *again,
                                   CVI_U32 *dgain) {
  ISP_SNS_STATE_S *state;
  CMOS_CHECK_POINTER(again);
  CMOS_CHECK_POINTER(dgain);
  IMX219_GET_CTX(pipe, state);
  CMOS_CHECK_POINTER(state);
  state->astSyncInfo[0].snsCfg.astI2cData[IMX219_AGAIN].u32Data =
      again[0] & 0xff;
  state->astSyncInfo[0].snsCfg.astI2cData[IMX219_DGAIN_H].u32Data =
      (dgain[0] >> 8) & 0x0f;
  state->astSyncInfo[0].snsCfg.astI2cData[IMX219_DGAIN_L].u32Data =
      dgain[0] & 0xff;
  return CVI_SUCCESS;
}

static CVI_S32 imx219_ae_cb(AE_SENSOR_EXP_FUNC_S *f) {
  CMOS_CHECK_POINTER(f);
  memset(f, 0, sizeof(*f));
  f->pfn_cmos_get_ae_default = imx219_get_ae_default;
  f->pfn_cmos_fps_set = imx219_fps_set;
  f->pfn_cmos_inttime_update = imx219_inttime_update;
  f->pfn_cmos_gains_update = imx219_gains_update;
  f->pfn_cmos_again_calc_table = imx219_again_calc;
  f->pfn_cmos_dgain_calc_table = imx219_dgain_calc;
  return CVI_SUCCESS;
}
/* UNVERIFIED_ON_HARDWARE: no sensor AWB/ISP calibration is supplied. */
static CVI_S32 imx219_awb(VI_PIPE pipe, AWB_SENSOR_DEFAULT_S *d) {
  (void)pipe;
  CMOS_CHECK_POINTER(d);
  memset(d, 0, sizeof(*d));
  d->u16InitGgain = 1024;
  d->u8AWBRunInterval = 1;
  return CVI_SUCCESS;
}
static CVI_S32 imx219_awb_cb(AWB_SENSOR_EXP_FUNC_S *f) {
  CMOS_CHECK_POINTER(f);
  memset(f, 0, sizeof(*f));
  f->pfn_cmos_get_awb_default = imx219_awb;
  return CVI_SUCCESS;
}
/* UNVERIFIED_ON_HARDWARE: bring-up-only ISP defaults, BLC deliberately disabled
 * and zero. */
static CVI_S32 imx219_isp(VI_PIPE pipe, ISP_CMOS_DEFAULT_S *d) {
  (void)pipe;
  CMOS_CHECK_POINTER(d);
  memset(d, 0, sizeof(*d));
  return CVI_SUCCESS;
}
static CVI_S32 imx219_blc(VI_PIPE pipe, ISP_CMOS_BLACK_LEVEL_S *d) {
  (void)pipe;
  CMOS_CHECK_POINTER(d);
  memcpy(d, &g_stImx219Blc, sizeof(*d));
  return CVI_SUCCESS;
}

static CVI_S32 imx219_reginfo(VI_PIPE pipe, ISP_SNS_SYNC_INFO_S *out) {
  ISP_SNS_STATE_S *s;
  ISP_SNS_SYNC_INFO_S *c, *old;
  ISP_I2C_DATA_S *i;
  CVI_BOOL firstSync;
  CVI_U32 n;
  static const CVI_U32 addr[] = {0x015a, 0x015b, 0x0157, 0x0158,
                                 0x0159, 0x0160, 0x0161};
  CMOS_CHECK_POINTER(out);
  IMX219_GET_CTX(pipe, s);
  CMOS_CHECK_POINTER(s);
  c = &s->astSyncInfo[0];
  old = &s->astSyncInfo[1];
  i = c->snsCfg.astI2cData;
  firstSync = !s->bSyncInit;
  if (firstSync || out->snsCfg.bConfig == CVI_FALSE) {
    c->snsCfg.enSnsType = SNS_I2C_TYPE;
    c->snsCfg.unComBus.s8I2cDev = g_aunImx219_BusInfo[pipe].s8I2cDev;
    c->snsCfg.u8Cfg2ValidDelayMax = 0;
    c->snsCfg.use_snsr_sram = CVI_TRUE;
    c->snsCfg.u32RegNum = IMX219_REGS_NUM;
    for (n = 0; n < IMX219_REGS_NUM; n++) {
      i[n].bUpdate = CVI_TRUE;
      i[n].u8DevAddr = imx219_i2c_addr;
      i[n].u32AddrByteNum = 2;
      i[n].u32DataByteNum = 1;
      i[n].u32RegAddr = addr[n];
    }
    if (firstSync) {
      i[0].u32Data = 1;
      i[1].u32Data = 0x90;
      i[2].u32Data = 0;
      i[3].u32Data = 1;
      i[4].u32Data = 0;
      i[5].u32Data = 6;
      i[6].u32Data = 0xe3;
    }
    c->snsCfg.need_update = CVI_TRUE;
    imx219_get_wdr_size(pipe, &c->ispCfg);
    c->ispCfg.need_update = CVI_TRUE;
    s->bSyncInit = CVI_TRUE;
  } else {
    c->snsCfg.need_update = CVI_FALSE;
    for (n = 0; n < IMX219_REGS_NUM; n++) {
      i[n].bUpdate = i[n].u32Data != old->snsCfg.astI2cData[n].u32Data;
      if (i[n].bUpdate)
        c->snsCfg.need_update = CVI_TRUE;
    }
    c->ispCfg.need_update =
        imx219_cmp_wdr_size(&c->ispCfg, &old->ispCfg) ? CVI_TRUE : CVI_FALSE;
  }
  memcpy(out, c, sizeof(*out));
  out->snsCfg.bConfig = CVI_FALSE;
  memcpy(old, c, sizeof(*old));
  s->au32FL[1] = s->au32FL[0];
  return CVI_SUCCESS;
}
static CVI_S32 imx219_image(VI_PIPE p, ISP_CMOS_SENSOR_IMAGE_MODE_S *m) {
  ISP_SNS_STATE_S *s;
  CMOS_CHECK_POINTER(m);
  IMX219_GET_CTX(p, s);
  CMOS_CHECK_POINTER(s);
  if (m->u16Width != 1920 || m->u16Height != 1080 || m->f32Fps <= 0 ||
      m->f32Fps > 30 || s->enWDRMode != WDR_MODE_NONE)
    return CVI_FAILURE;
  s->u8ImgMode = IMX219_MODE_1080P30;
  s->bSyncInit = CVI_FALSE;
  return CVI_SUCCESS;
}
static CVI_S32 imx219_wdr(VI_PIPE p, CVI_U8 m) {
  ISP_SNS_STATE_S *s;
  IMX219_GET_CTX(p, s);
  CMOS_CHECK_POINTER(s);
  if (m != WDR_MODE_NONE)
    return CVI_FAILURE;
  s->enWDRMode = m;
  s->bSyncInit = CVI_FALSE;
  return CVI_SUCCESS;
}
static CVI_VOID imx219_global(VI_PIPE p) {
  ISP_SNS_STATE_S *s;
  IMX219_GET_CTX(p, s);
  if (!s)
    return;
  memset(s, 0, sizeof(*s));
  s->u8ImgMode = IMX219_MODE_1080P30;
  s->enWDRMode = WDR_MODE_NONE;
  s->u32FLStd = s->au32FL[0] = s->au32FL[1] = IMX219_VTS_30;
}
static CVI_S32 imx219_sensor_cb(ISP_SENSOR_EXP_FUNC_S *f) {
  CMOS_CHECK_POINTER(f);
  memset(f, 0, sizeof(*f));
  f->pfn_cmos_sensor_init = imx219_init;
  f->pfn_cmos_sensor_exit = imx219_exit;
  f->pfn_cmos_sensor_global_init = imx219_global;
  f->pfn_cmos_set_image_mode = imx219_image;
  f->pfn_cmos_set_wdr_mode = imx219_wdr;
  f->pfn_cmos_get_isp_default = imx219_isp;
  f->pfn_cmos_get_isp_black_level = imx219_blc;
  f->pfn_cmos_get_sns_reg_info = imx219_reginfo;
  return CVI_SUCCESS;
}
static CVI_S32 imx219_ctxinit(VI_PIPE p) {
  if (!g_pastImx219[p])
    g_pastImx219[p] = malloc(sizeof(*g_pastImx219[p]));
  if (!g_pastImx219[p])
    return -ENOMEM;
  imx219_global(p);
  return CVI_SUCCESS;
}
static void imx219_ctxexit(VI_PIPE p) {
  free(g_pastImx219[p]);
  g_pastImx219[p] = CVI_NULL;
}
static CVI_S32 imx219_register(VI_PIPE p, ALG_LIB_S *a, ALG_LIB_S *w) {
  ISP_SENSOR_REGISTER_S i;
  AE_SENSOR_REGISTER_S e;
  AWB_SENSOR_REGISTER_S b;
  ISP_SNS_ATTR_INFO_S x = {.eSensorId = IMX219_ID};
  CVI_S32 r;
  CMOS_CHECK_POINTER(a);
  CMOS_CHECK_POINTER(w);
  if (imx219_ctxinit(p))
    return CVI_FAILURE;
  imx219_sensor_cb(&i.stSnsExp);
  if ((r = CVI_ISP_SensorRegCallBack(p, &x, &i)))
    goto fail;
  imx219_ae_cb(&e.stAeExp);
  if ((r = CVI_AE_SensorRegCallBack(p, a, &x, &e)))
    goto ui;
  imx219_awb_cb(&b.stAwbExp);
  if ((r = CVI_AWB_SensorRegCallBack(p, w, &x, &b)))
    goto ua;
  return CVI_SUCCESS;
ua:
  CVI_AE_SensorUnRegCallBack(p, a, IMX219_ID);
ui:
  CVI_ISP_SensorUnRegCallBack(p, IMX219_ID);
fail:
  imx219_ctxexit(p);
  return r;
}
static CVI_S32 imx219_unregister(VI_PIPE p, ALG_LIB_S *a, ALG_LIB_S *w) {
  CVI_S32 r, first = CVI_SUCCESS;
  CMOS_CHECK_POINTER(a);
  CMOS_CHECK_POINTER(w);
  r = CVI_AWB_SensorUnRegCallBack(p, w, IMX219_ID);
  if (r && first == CVI_SUCCESS)
    first = r;
  r = CVI_AE_SensorUnRegCallBack(p, a, IMX219_ID);
  if (r && first == CVI_SUCCESS)
    first = r;
  r = CVI_ISP_SensorUnRegCallBack(p, IMX219_ID);
  if (r && first == CVI_SUCCESS)
    first = r;
  if (first == CVI_SUCCESS)
    imx219_ctxexit(p);
  return first;
}
static CVI_S32 imx219_bus(VI_PIPE p, ISP_SNS_COMMBUS_U b) {
  g_aunImx219_BusInfo[p] = b;
  return CVI_SUCCESS;
}
static CVI_S32 imx219_setinit(VI_PIPE p, ISP_INIT_ATTR_S *i) {
  CMOS_CHECK_POINTER(i);
  g_init_exp[p] = i->u32Exposure;
  g_lines_per_500ms[p] = i->u32LinesPer500ms;
  return CVI_SUCCESS;
}
static CVI_S32 imx219_rx(VI_PIPE p, SNS_COMBO_DEV_ATTR_S *r) {
  (void)p;
  CMOS_CHECK_POINTER(r);
  memcpy(r, &imx219_rx_attr, sizeof(*r));
  r->img_size.width = 1920;
  r->img_size.height = 1080;
  return CVI_SUCCESS;
}
static CVI_S32 imx219_patch(RX_INIT_ATTR_S *x) {
  int n;
  CMOS_CHECK_POINTER(x);
  if (x->MipiDev >= VI_MAX_DEV_NUM ||
      imx219_rx_attr.input_mode != INPUT_MODE_MIPI)
    return CVI_FAILURE;
  imx219_rx_attr.devno = x->MipiDev;
  for (n = 0; n < MIPI_LANE_NUM + 1; n++) {
    imx219_rx_attr.mipi_attr.lane_id[n] = x->as16LaneId[n];
    imx219_rx_attr.mipi_attr.pn_swap[n] = x->as8PNSwap[n];
  }
  if (x->stMclkAttr.bMclkEn)
    imx219_rx_attr.mclk.cam = x->stMclkAttr.u8Mclk;
  return CVI_SUCCESS;
}
static CVI_VOID imx219_addr(CVI_S32 a) {
  if (a == 0x10)
    imx219_i2c_addr = a;
}
ISP_SNS_OBJ_S stSnsImx219_Obj = {.pfnRegisterCallback = imx219_register,
                                 .pfnUnRegisterCallback = imx219_unregister,
                                 .pfnStandby = imx219_standby,
                                 .pfnRestart = imx219_restart,
                                 .pfnMirrorFlip = imx219_mirror_flip,
                                 .pfnWriteReg = imx219_write_register,
                                 .pfnReadReg = imx219_read_register,
                                 .pfnSetBusInfo = imx219_bus,
                                 .pfnSetInit = imx219_setinit,
                                 .pfnPatchRxAttr = imx219_patch,
                                 .pfnPatchI2cAddr = imx219_addr,
                                 .pfnGetRxAttr = imx219_rx,
                                 .pfnExpSensorCb = imx219_sensor_cb,
                                 .pfnExpAeCb = imx219_ae_cb,
                                 .pfnSnsProbe = imx219_probe};
