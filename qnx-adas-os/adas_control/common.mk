NAME = adas_control
SRCS = adas_control_main.cpp BehaviorPlanner.cpp LateralController.cpp LongitudinalController.cpp JerkLimiter.cpp SignalActuatorManager.cpp Types.cpp

include $(dir $(abspath $(lastword $(MAKEFILE_LIST))))../common.mk
