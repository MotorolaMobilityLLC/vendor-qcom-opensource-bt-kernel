KERNEL_SRC ?= /lib/modules/$(shell uname -r)/build
M ?= $(shell pwd)

ifeq ($(TARGET_SUPPORT), pebble)
BT_ROOT=$(M)
else
BT_ROOT=$(KERNEL_SRC)/$(M)
endif

KBUILD_OPTIONS+=  BT_ROOT=$(BT_ROOT)


all: modules

%:

	$(MAKE) -C $(KERNEL_SRC) M=$(M) modules $(KBUILD_OPTIONS)

modules_install:
	$(MAKE) INSTALL_MOD_STRIP=1 -C $(KERNEL_SRC) M=$(M) modules_install

clean:
	$(MAKE) -C $(KERNEL_SRC) M=$(M) clean
