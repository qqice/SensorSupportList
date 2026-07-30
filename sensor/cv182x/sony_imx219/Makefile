# SPDX-License-Identifier: BSD-3-Clause

SHELL = /bin/bash
ifeq ($(PARAM_FILE), )
PARAM_FILE=../../../../../Makefile.param
include $(PARAM_FILE)
endif
SDIR=$(PWD)
SRCS=$(wildcard $(SDIR)/*.c)
INCS=-I$(MW_INC) -I$(ISP_INC) -I$(KERNEL_INC) -I./include
OBJS=$(SRCS:.c=.o)
DEPS=$(SRCS:.c=.d)
TARGET_A=$(MW_LIB)/libsns_imx219.a
TARGET_SO=$(MW_LIB)/libsns_imx219.so
all: $(TARGET_A) $(TARGET_SO)
$(SDIR)/%.o: $(SDIR)/%.c
	@$(CC) $(DEPFLAGS) $(CFLAGS) $(INCS) $(PROJ_CFLAGS) -c $< -o $@
$(TARGET_A): $(OBJS)
	@$(AR) $(ARFLAGS) $@ $(OBJS)
$(TARGET_SO): $(OBJS)
	@$(LD) $(LDFLAGS) -o $@ --start-group $(OBJS) --end-group
clean:
	@rm -f $(OBJS) $(DEPS) $(TARGET_A) $(TARGET_SO)
-include $(DEPS)
