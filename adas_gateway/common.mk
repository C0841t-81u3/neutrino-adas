NAME = adas_gateway
SRCS = adas_gateway_main.cpp QnxTcpServer.cpp TelemetryCodec.cpp Types.cpp
LIBS += socket

include $(dir $(abspath $(lastword $(MAKEFILE_LIST))))../common.mk
