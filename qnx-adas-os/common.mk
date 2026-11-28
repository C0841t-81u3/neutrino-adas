# Capture ADAS_ROOT (qnx-adas-os/) BEFORE including $(QCONFIG), which appends to MAKEFILE_LIST
ADAS_ROOT := $(patsubst %/,%,$(dir $(abspath $(lastword $(MAKEFILE_LIST)))))

ifndef QCONFIG
QCONFIG=qconfig.mk
endif
include $(QCONFIG)

EXTRA_SRCVPATH += $(ADAS_ROOT)/src $(ADAS_ROOT)/src/apps $(ADAS_ROOT)/src/perception
EXTRA_INCVPATH += $(ADAS_ROOT)/include

CCFLAGS += -Wc,-Wall -Wc,-Wextra -Wc,-Werror
CXXFLAGS += -Wc,-Wall -Wc,-Wextra -Wc,-Werror

STAGE_DIR = $(ADAS_ROOT)/nto/$(if $(filter aarch64,$(CPU)),aarch64/o-le,x86_64/o)
POST_TARGET = $(STAGE_DIR)/$(NAME)
EXTRA_CLEAN += $(STAGE_DIR)/$(NAME)

# This has to be included last
include $(MKFILES_ROOT)/qtargets.mk

$(STAGE_DIR)/$(NAME): $(FULLNAME)
	@mkdir -p $(STAGE_DIR)
	@cp -f $(FULLNAME) $(STAGE_DIR)/$(NAME)
