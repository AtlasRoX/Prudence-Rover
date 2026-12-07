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

PROCS = rover_io perception motor_rm verifier supervisor ai_planner mapdump rt_probe cpuhog
TESTS = test_elevmap test_nav test_verify test_mlp test_energy

all: $(addprefix $(OUT)/,$(PROCS))

$(OUT)/rover_io: src/rover_io/rover_io.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< -lsocket -lm

$(OUT)/perception: src/perception/perception.c lib/elevmap.c lib/trav.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< lib/elevmap.c lib/trav.c -lm

$(OUT)/motor_rm: src/motor_rm/motor_rm.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< -lm

$(OUT)/verifier: src/verifier/verifier.c lib/elevmap.c lib/astar.c lib/pursuit.c lib/verify.c lib/trav.c lib/energy.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< lib/elevmap.c lib/astar.c lib/pursuit.c lib/verify.c lib/trav.c lib/energy.c -lm

$(OUT)/supervisor: src/supervisor/supervisor.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $<

$(OUT)/rt_probe: tools/rt_probe.c | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $<

$(OUT)/cpuhog: tools/cpuhog.c | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $<

AI_SRCS = lib/aifeat.c lib/mlp.c lib/elevmap.c lib/verify.c lib/trav.c
$(OUT)/ai_planner: src/ai_planner/ai_planner.c $(AI_SRCS) lib/mlp_weights.h $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< $(AI_SRCS) -lm

$(OUT)/mapdump: src/tools/mapdump.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $<

# AI planner tools (host): dataset generator, then the evaluator once
# lib/mlp_weights.h exists (made by ai/train.py).
AILIBS = lib/aifeat.c lib/elevmap.c lib/astar.c lib/verify.c lib/trav.c lib/energy.c
aigen: $(HOSTOUT)/aigen
aieval: $(HOSTOUT)/aieval

$(HOSTOUT)/aigen: tools/aigen.c $(AILIBS) $(HDRS) | $(HOSTOUT)
	$(HOSTCC) $(CFLAGS) -o $@ $< $(AILIBS) -lm

$(HOSTOUT)/aieval: tools/aigen.c $(AILIBS) lib/mlp.c lib/mlp_weights.h $(HDRS) | $(HOSTOUT)
	$(HOSTCC) $(CFLAGS) -DWITH_MLP -o $@ $< $(AILIBS) lib/mlp.c -lm

test: $(addprefix $(HOSTOUT)/,$(TESTS))
	@for t in $^; do $$t || exit 1; done

$(HOSTOUT)/test_elevmap: tests/test_elevmap.c lib/elevmap.c $(HDRS) | $(HOSTOUT)
	$(HOSTCC) $(CFLAGS) -fsanitize=address,undefined -o $@ $< lib/elevmap.c -lm

$(HOSTOUT)/test_nav: tests/test_nav.c lib/astar.c lib/pursuit.c $(HDRS) | $(HOSTOUT)
	$(HOSTCC) $(CFLAGS) -fsanitize=address,undefined -o $@ $< lib/astar.c lib/pursuit.c -lm

$(HOSTOUT)/test_verify: tests/test_verify.c lib/verify.c lib/elevmap.c lib/trav.c $(HDRS) | $(HOSTOUT)
	$(HOSTCC) $(CFLAGS) -fsanitize=address,undefined -o $@ $< lib/verify.c lib/elevmap.c lib/trav.c -lm

$(HOSTOUT)/test_energy: tests/test_energy.c lib/energy.c lib/trav.c $(HDRS) | $(HOSTOUT)
	$(HOSTCC) $(CFLAGS) -fsanitize=address,undefined -o $@ $< lib/energy.c lib/trav.c -lm

$(HOSTOUT)/test_mlp: tests/test_mlp.c lib/mlp.c lib/mlp_weights.h lib/mlp_testvec.h $(HDRS) | $(HOSTOUT)
	$(HOSTCC) $(CFLAGS) -fsanitize=address,undefined -o $@ $< lib/mlp.c -lm

$(OUT) $(HOSTOUT):
	mkdir -p $@

clean:
	rm -rf out

.PHONY: all test clean
