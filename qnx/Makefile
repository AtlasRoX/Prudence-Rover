# PRUDENCE QNX processes.
#   make        cross-compile for QNX x86_64 (first: source ~/qnx800/qnxsdp-env.sh)
#   make test   build and run the host unit tests with gcc (ASan + UBSan)
#   make models AI model files for the hot-swap demo, signed with the key in
#               $(MODEL_KEY) (never in the repo; see scripts/model_sign.sh)
#   make clean

QCC     = qcc -Vgcc_ntox86_64
HOSTCC  = gcc
CFLAGS  = -O2 -g -Wall -Wextra -std=gnu11 -Icommon -Ilib
OUT     = out/x86_64
HOSTOUT = out/host
GEN     = out/gen
MODELS  = out/models
MODEL_KEY ?= $(HOME)/.prudence/model_sign.key
HDRS    = common/*.h lib/*.h

PROCS = rover_io perception motor_rm verifier supervisor ai_planner mapdump rt_probe cpuhog modelctl bbdump roverwatch
TESTS = test_elevmap test_nav test_verify test_mlp test_energy

all: $(addprefix $(OUT)/,$(PROCS))

$(OUT)/rover_io: src/rover_io/rover_io.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< -lsocket -lm -lslog2

$(OUT)/perception: src/perception/perception.c lib/elevmap.c lib/trav.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< lib/elevmap.c lib/trav.c -lm

$(OUT)/motor_rm: src/motor_rm/motor_rm.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< -lm -lslog2

$(OUT)/verifier: src/verifier/verifier.c lib/elevmap.c lib/astar.c lib/pursuit.c lib/verify.c lib/trav.c lib/energy.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< lib/elevmap.c lib/astar.c lib/pursuit.c lib/verify.c lib/trav.c lib/energy.c -lm -lslog2

$(OUT)/supervisor: src/supervisor/supervisor.c $(GEN)/model_pubkey.h $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -I$(GEN) -o $@ $< -lm -lslog2 -lqcrypto -lsecpol

# The model-signing public key, compiled into the supervisor.
$(GEN)/model_pubkey.h: keys/model_sign_pub.pem | $(GEN)
	{ echo '/* Generated from $<. Do not edit. */'; echo 'static const char MODEL_PUBKEY_PEM[] ='; \
	  tr -d '\r' < $< | sed 's/.*/    "&\\n"/'; echo ';'; } > $@

$(OUT)/modelctl: tools/modelctl.c $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $<

$(OUT)/bbdump: tools/bbdump.c common/prudence_fmt.h | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< -lm

$(OUT)/roverwatch: tools/roverwatch.c | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $<

$(OUT)/rt_probe: tools/rt_probe.c | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $<

$(OUT)/cpuhog: tools/cpuhog.c | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $<

AI_SRCS = lib/aifeat.c lib/mlp.c lib/elevmap.c lib/verify.c lib/trav.c
$(OUT)/ai_planner: src/ai_planner/ai_planner.c $(AI_SRCS) lib/mlp_weights.h $(HDRS) | $(OUT)
	$(QCC) $(CFLAGS) -o $@ $< $(AI_SRCS) -lm -lslog2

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

# Host tools for the black box and the AI models.
$(HOSTOUT)/bbdump: tools/bbdump.c common/prudence_fmt.h | $(HOSTOUT)
	$(HOSTCC) $(CFLAGS) -o $@ $< -lm

$(HOSTOUT)/mkmodel: tools/mkmodel.c lib/mlp.c lib/mlp_weights.h lib/mlp.h common/prudence_fmt.h | $(HOSTOUT)
	$(HOSTCC) $(CFLAGS) -o $@ $< lib/mlp.c -lm

# Model 2: the built-in weights as a signed file (a normal update).
# Model 3: a faulty retrain whose paths zigzag (rolled back on probation).
# Model 4: model 2 altered after signing (refused: bad signature).
models: $(HOSTOUT)/mkmodel | $(MODELS)
	$(HOSTOUT)/mkmodel -o $(MODELS)/model2.pmdl -i 2 -n "retrain 2 (same data, signed update)"
	$(HOSTOUT)/mkmodel -o $(MODELS)/model3.pmdl -i 3 -z
	../scripts/model_sign.sh $(MODEL_KEY) $(MODELS)/model2.pmdl $(MODELS)/model3.pmdl
	cp $(MODELS)/model2.pmdl $(MODELS)/model4.pmdl
	cp $(MODELS)/model2.pmdl.sig $(MODELS)/model4.pmdl.sig
	printf 'X' | dd of=$(MODELS)/model4.pmdl bs=1 seek=1000 conv=notrunc 2>/dev/null
	@echo "models in $(MODELS): model2 (good), model3 (faulty, signed), model4 (tampered)"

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

$(OUT) $(HOSTOUT) $(GEN) $(MODELS):
	mkdir -p $@

clean:
	rm -rf out

.PHONY: all test clean
