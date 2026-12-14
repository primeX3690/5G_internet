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
	rm -f libntn_core.so ntn_selftest ntn_golden_test ntn_core_fixed_only.o libntn_chan.so ntn_hitl ntn_hitl_licensed ntn_hitl_aarch64 libntn_sdk.so ntn_sdk.dll libntn_sdk.dll.a ntn_hwid ntn_hwid.exe

# DSP kernel for scripts/rf_channel_emulator.py
chan: libntn_chan.so
libntn_chan.so: chan_kernel.c
	$(CC) -std=c99 -O3 -Wall -Wextra -shared -fPIC -o $@ chan_kernel.c -lm
.PHONY: chan

# ---------------------------------------------------------------- v0.4: real-time loop, HITL daemon, licensed SDK
MONO     = third_party/monocypher/monocypher.c third_party/monocypher/monocypher-ed25519.c
RT_SRC   = rt_loop.c ntn_core.c
RT_HDR   = rt_loop.h ntn_core.h ntn_weights.h
PUBKEY  ?= license_pubkey.h
OUT     ?= .
SDK_SRC  = ntn_sdk.c license.c $(RT_SRC) $(MONO)
SDKFLAGS = -std=c99 -O2 -Wall -fvisibility=hidden -DNTN_PUBKEY_FILE='"$(abspath $(PUBKEY))"'
WINCC   ?= x86_64-w64-mingw32-gcc

daemon: ntn_hitl
ntn_hitl: hitl_daemon.c mavlink_min.c mavlink_min.h $(RT_SRC) $(RT_HDR)
	$(CC) $(CFLAGS) -o $@ hitl_daemon.c mavlink_min.c $(RT_SRC) third_party/monocypher/monocypher.c -lm -lpthread

# daemon that refuses to start without a valid licence (ship this one)
daemon-licensed: license.c license.h $(PUBKEY) hitl_daemon.c mavlink_min.c $(RT_SRC) $(RT_HDR)
	$(CC) $(SDKFLAGS) -s -DNTN_LICENSED -o $(OUT)/ntn_hitl_licensed hitl_daemon.c mavlink_min.c license.c $(RT_SRC) $(MONO) -lm -lpthread

sdk: $(SDK_SRC) ntn_sdk.h license.h $(PUBKEY)
	$(CC) $(SDKFLAGS) -shared -fPIC -s -o $(OUT)/libntn_sdk.so $(SDK_SRC) -lm -lpthread
	$(CC) $(SDKFLAGS) -s -o $(OUT)/ntn_hwid sdk_hwid.c license.c $(MONO)

sdk-windows: $(SDK_SRC) ntn_sdk.h license.h $(PUBKEY)
	$(WINCC) $(SDKFLAGS) -shared -s -static-libgcc -o $(OUT)/ntn_sdk.dll $(SDK_SRC) -Wl,--out-implib,$(OUT)/libntn_sdk.dll.a -liphlpapi -ladvapi32
	$(WINCC) $(SDKFLAGS) -s -static -o $(OUT)/ntn_hwid.exe sdk_hwid.c license.c $(MONO) -liphlpapi -ladvapi32

# cross-build the daemon for Raspberry Pi 64-bit / Jetson
daemon-aarch64:
	aarch64-linux-gnu-gcc $(CFLAGS) -static -o $(OUT)/ntn_hitl_aarch64 hitl_daemon.c mavlink_min.c $(RT_SRC) third_party/monocypher/monocypher.c -lm -lpthread
.PHONY: daemon daemon-licensed sdk sdk-windows daemon-aarch64
