NAME = adas_perception
SRCS = adas_perception_main.cpp ForwardRadar.cpp BlindSpotMonitor.cpp LidarClusterer.cpp KalmanObjectTracker.cpp PerceptionSelfTest.cpp Types.cpp

include $(dir $(abspath $(lastword $(MAKEFILE_LIST))))../common.mk
