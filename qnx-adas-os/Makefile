EARLY_DIRS = adas_safety_supervisor adas_perception adas_control adas_gateway

ifndef QRECURSE
QRECURSE=recurse.mk
ifdef QCONFIG
QRDIR=$(dir $(QCONFIG))
endif
endif
include $(QRDIR)$(QRECURSE)
