CC ?= gcc
CFLAGS ?= -std=c99 -O2 -Wall -Wextra -pedantic
all: libntn_core.so ntn_selftest ntn_golden_test ntn_core_fixed_only.o
libntn_core.so: ntn_core.c ntn_core.h ntn_weights.h
	$(CC) $(CFLAGS) -shared -fPIC -o $@ ntn_core.c -lm
ntn_selftest: selftest.c ntn_core.c ntn_core.h ntn_weights.h
	$(CC) $(CFLAGS) -o $@ selftest.c ntn_core.c -lm
ntn_golden_test: golden_test.c ntn_core.c ntn_core.h ntn_weights.h
	$(CC) $(CFLAGS) -o $@ golden_test.c ntn_core.c -lm
# integer-only network (no float weights shipped); object size shows the flash cost of the fixed-point build
ntn_core_fixed_only.o: ntn_core.c ntn_core.h ntn_weights.h
	$(CC) $(CFLAGS) -DNTN_NO_FLOAT_WEIGHTS -c -o $@ ntn_core.c
# Embedded cross-builds (examples; needs the toolchain):  make CC=arm-none-eabi-gcc CFLAGS="-std=c99 -Os -mcpu=cortex-r5 -mfloat-abi=hard"
clean:
	rm -f libntn_core.so ntn_selftest ntn_golden_test ntn_core_fixed_only.o
