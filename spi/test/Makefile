# KUnit Test Makefile for spi (spi_cnss_proto, parsing layer)

ccflags-y += -I$(BT_ROOT)
ccflags-y += -I$(BT_ROOT)/../spi
ccflags-y += -I$(BT_ROOT)/../spi/include
ccflags-y += -I$(src)
ccflags-y += -Wno-missing-prototypes
ccflags-y += -Wno-missing-declarations
ccflags-y += -Wno-unused-variable
ccflags-y += -Wno-unused-function
ccflags-y += -Wno-pointer-arith
ccflags-y += -Wno-error=pointer-arith
ccflags-y += -Wno-error
ccflags-y += -DDEBUG

# Add GCOV compiler flags
ccflags-y += -fprofile-arcs -ftest-coverage
GCOV_PROFILE_uwb_spi_kunit_test.o := y

obj-m += uwb_spi_kunit_test.o
