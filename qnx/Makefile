# PRUDENCE QNX processes.
#   make        cross-compile for QNX x86_64 (first: source ~/qnx800/qnxsdp-env.sh)
#   make test   build and run the host unit tests with gcc (ASan + UBSan)
#   make clean

QCC     = qcc -Vgcc_ntox86_64
HOSTCC  = gcc
CFLAGS  = -O2 -g -Wall -Wextra -std=gnu11 -Icommon -Ilib
OUT     = out/x86_64
HOSTOUT = out/host
HDRS    = common/*.h lib/*.h

PROCS = rover_io perception motor_rm verifier mapdump
TESTS = test_elevmap test_nav

all: $(addprefix $(OUT)/,$(PROCS))

$(OUT)/rover_io: src/rover_io/rover_io.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< -lsocket

$(OUT)/perception: src/perception/perception.c lib/elevmap.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< lib/elevmap.c -lm

$(OUT)/motor_rm: src/motor_rm/motor_rm.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< -lm

$(OUT)/verifier: src/verifier/verifier.c lib/elevmap.c lib/astar.c lib/pursuit.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< lib/elevmap.c lib/astar.c lib/pursuit.c -lm

$(OUT)/mapdump: src/tools/mapdump.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $<

test: $(addprefix $(HOSTOUT)/,$(TESTS))
	@for t in $^; do $$t || exit 1; done

$(HOSTOUT)/test_elevmap: tests/test_elevmap.c lib/elevmap.c $(HDRS) | $(HOSTOUT)
	$(HOSTCC) $(CFLAGS) -fsanitize=address,undefined -o $@ $< lib/elevmap.c -lm

$(HOSTOUT)/test_nav: tests/test_nav.c lib/astar.c lib/pursuit.c $(HDRS) | $(HOSTOUT)
	$(HOSTCC) $(CFLAGS) -fsanitize=address,undefined -o $@ $< lib/astar.c lib/pursuit.c -lm

$(OUT) $(HOSTOUT):
	mkdir -p $@

clean:
	rm -rf out

.PHONY: all test clean
