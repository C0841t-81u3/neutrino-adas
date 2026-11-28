NAME = adas_safety_supervisor
SRCS = adas_safety_supervisor_main.cpp Types.cpp

include $(dir $(abspath $(lastword $(MAKEFILE_LIST))))../common.mk
