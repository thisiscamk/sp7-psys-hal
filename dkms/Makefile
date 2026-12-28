KVER ?= $(shell uname -r)
KDIR ?= /lib/modules/$(KVER)/build
IPU4_DIR := $(CURDIR)/drivers/media/pci/intel/ipu4

.PHONY: all modules clean

all: modules

modules:
	$(MAKE) -C $(KDIR) \
		M=$(IPU4_DIR) \
		EXTERNAL_BUILD=1 \
		srcpath=$(IPU4_DIR) \
		KCFLAGS="-I$(CURDIR)/include" \
		CONFIG_VIDEO_INTEL_IPU=m \
		CONFIG_VIDEO_INTEL_IPU4P=y \
		CONFIG_VIDEO_INTEL_IPU_FW_LIB=y \
		modules

clean:
	$(MAKE) -C $(KDIR) M=$(IPU4_DIR) clean
