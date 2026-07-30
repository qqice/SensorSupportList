// SPDX-License-Identifier: BSD-3-Clause
/*
 * The 1920x1080 register sequence is derived from imx219_mode1 in
 * 6by9/raspiraw at commit b770dd2b3302d6ba33996e0451aefc0eb20b97e9.
 *
 * Copyright (c) 2017, Raspberry Pi Foundation
 * Copyright (c) 2017, Dave Stevenson
 */

#include "cvi_debug.h"
#include "cvi_sns_ctrl.h"
#include "imx219_cmos_ex.h"
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <stdio.h>
#include <sys/ioctl.h>
#include <unistd.h>

CVI_U8 imx219_i2c_addr = 0x10;
static int g_fd[VI_MAX_PIPE_NUM] = {[0 ... VI_MAX_PIPE_NUM - 1] = -1};

static CVI_S32 imx219_i2c_init(VI_PIPE pipe) {
  char name[16];
  int bus, ret;
  if (g_fd[pipe] >= 0)
    return CVI_SUCCESS;
  bus = g_aunImx219_BusInfo[pipe].s8I2cDev;
  if (bus < 0)
    return CVI_FAILURE;
  snprintf(name, sizeof(name), "/dev/i2c-%d", bus);
  g_fd[pipe] = open(name, O_RDWR);
  if (g_fd[pipe] < 0) {
    CVI_TRACE_SNS(CVI_DBG_ERR, "open %s failed\n", name);
    return CVI_FAILURE;
  }
  ret = ioctl(g_fd[pipe], I2C_SLAVE_FORCE, imx219_i2c_addr);
  if (ret < 0) {
    CVI_TRACE_SNS(CVI_DBG_ERR, "I2C_SLAVE_FORCE failed\n");
    close(g_fd[pipe]);
    g_fd[pipe] = -1;
    return CVI_FAILURE;
  }
  return CVI_SUCCESS;
}

int imx219_write_register(VI_PIPE pipe, int addr, int data) {
  CVI_U8 buf[3] = {(addr >> 8) & 0xff, addr & 0xff, data & 0xff};
  if (g_fd[pipe] < 0 || write(g_fd[pipe], buf, sizeof(buf)) != sizeof(buf)) {
    CVI_TRACE_SNS(CVI_DBG_ERR, "IMX219 write 0x%04x failed\n", addr);
    return CVI_FAILURE;
  }
  return CVI_SUCCESS;
}

int imx219_read_register(VI_PIPE pipe, int addr) {
  CVI_U8 buf[2] = {(addr >> 8) & 0xff, addr & 0xff};
  if (g_fd[pipe] < 0 || write(g_fd[pipe], buf, 2) != 2 ||
      read(g_fd[pipe], buf, 1) != 1) {
    CVI_TRACE_SNS(CVI_DBG_ERR, "IMX219 read 0x%04x failed\n", addr);
    return CVI_FAILURE;
  }
  return buf[0];
}

void imx219_standby(VI_PIPE pipe) {
  if (imx219_write_register(pipe, 0x0100, 0) != CVI_SUCCESS)
    CVI_TRACE_SNS(CVI_DBG_ERR, "IMX219 standby failed\n");
}
void imx219_restart(VI_PIPE pipe) {
  if (imx219_write_register(pipe, 0x0100, 1) != CVI_SUCCESS)
    CVI_TRACE_SNS(CVI_DBG_ERR, "IMX219 restart failed\n");
}
void imx219_mirror_flip(VI_PIPE pipe, ISP_SNS_MIRRORFLIP_TYPE_E mode) {
  int val = imx219_read_register(pipe, 0x0172);
  if (val < 0)
    return;
  val &= ~3;
  if (mode == ISP_SNS_MIRROR || mode == ISP_SNS_MIRROR_FLIP)
    val |= 1;
  if (mode == ISP_SNS_FLIP || mode == ISP_SNS_MIRROR_FLIP)
    val |= 2;
  if (imx219_write_register(pipe, 0x0172, val) != CVI_SUCCESS)
    CVI_TRACE_SNS(CVI_DBG_ERR, "IMX219 orientation update failed\n");
}

int imx219_probe(VI_PIPE pipe) {
  int high, low;
  if (imx219_i2c_init(pipe) != CVI_SUCCESS)
    return CVI_FAILURE;
  high = imx219_read_register(pipe, 0x0000);
  low = imx219_read_register(pipe, 0x0001);
  if (high != 0x02 || low != 0x19) {
    CVI_TRACE_SNS(CVI_DBG_ERR, "IMX219 ID mismatch: %02x %02x\n", high, low);
    return CVI_FAILURE;
  }
  return CVI_SUCCESS;
}

struct imx219_reg {
  CVI_U16 addr;
  CVI_U8 val;
};
/* Raspberry Pi mode 1, with explicit RAW10, VTS and output-size defaults. */
static const struct imx219_reg imx219_1080p[] = {
    {0x0100, 0},    {0x30eb, 5},    {0x30eb, 12},   {0x300a, 0xff},
    {0x300b, 0xff}, {0x30eb, 5},    {0x30eb, 9},    {0x0114, 1},
    {0x0128, 0},    {0x012a, 0x18}, {0x012b, 0},    {0x0160, 6},
    {0x0161, 0xe3}, {0x0162, 0x0d}, {0x0163, 0x78}, {0x0164, 2},
    {0x0165, 0xa8}, {0x0166, 0x0a}, {0x0167, 0x27}, {0x0168, 2},
    {0x0169, 0xb4}, {0x016a, 6},    {0x016b, 0xeb}, {0x016c, 7},
    {0x016d, 0x80}, {0x016e, 4},    {0x016f, 0x38}, {0x0170, 1},
    {0x0171, 1},    {0x0172, 0},    {0x0174, 0},    {0x0175, 0},
    {0x018c, 0x0a}, {0x018d, 0x0a}, {0x0301, 5},    {0x0303, 1},
    {0x0304, 3},    {0x0305, 3},    {0x0306, 0},    {0x0307, 0x39},
    {0x0309, 0x0a}, {0x030b, 1},    {0x030c, 0},    {0x030d, 0x72},
    {0x0624, 7},    {0x0625, 0x80}, {0x0626, 4},    {0x0627, 0x38},
    {0x455e, 0},    {0x471e, 0x4b}, {0x4767, 0x0f}, {0x4750, 0x14},
    {0x4540, 0},    {0x47b4, 0x14}, {0x4713, 0x30}, {0x478b, 0x10},
    {0x478f, 0x10}, {0x4793, 0x10}, {0x4797, 0x0e}, {0x479b, 0x0e},
    {0x0162, 0x0d}, {0x0163, 0x78}};
static CVI_S32 imx219_default_reg_init(VI_PIPE pipe) {
  CVI_U32 i;
  ISP_SNS_STATE_S *state = g_pastImx219[pipe];
  if (!state || state->astSyncInfo[0].snsCfg.u32RegNum != 7) {
    CVI_TRACE_SNS(CVI_DBG_ERR, "IMX219 sync register state invalid\n");
    return CVI_FAILURE;
  }
  for (i = 0; i < state->astSyncInfo[0].snsCfg.u32RegNum; i++)
    if (imx219_write_register(
            pipe, state->astSyncInfo[0].snsCfg.astI2cData[i].u32RegAddr,
            state->astSyncInfo[0].snsCfg.astI2cData[i].u32Data) != CVI_SUCCESS)
      return CVI_FAILURE;
  return CVI_SUCCESS;
}
void imx219_init(VI_PIPE pipe) {
  CVI_U32 i;
  if (!g_pastImx219[pipe] || imx219_i2c_init(pipe) != CVI_SUCCESS)
    return;
  usleep(10000);
  for (i = 0; i < sizeof(imx219_1080p) / sizeof(imx219_1080p[0]); i++)
    if (imx219_write_register(pipe, imx219_1080p[i].addr,
                              imx219_1080p[i].val) != CVI_SUCCESS)
      return;
  if (imx219_default_reg_init(pipe) != CVI_SUCCESS)
    return;
  if (imx219_write_register(pipe, 0x0100, 1) != CVI_SUCCESS)
    return;
  g_pastImx219[pipe]->bInit = CVI_TRUE;
}
void imx219_exit(VI_PIPE pipe) {
  if (g_fd[pipe] >= 0) {
    imx219_standby(pipe);
    close(g_fd[pipe]);
    g_fd[pipe] = -1;
  }
}
