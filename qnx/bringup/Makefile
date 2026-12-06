# D0 bring-up programs.
#   make          cross-compile for QNX x86_64 (needs: source ~/qnx800/qnxsdp-env.sh)
#   make host     build with the host gcc, for a quick local test
CC_QNX  = qcc -Vgcc_ntox86_64
CC_HOST = gcc
CFLAGS  = -O2 -Wall -Wextra

OUT_QNX  = out/x86_64
OUT_HOST = out/host

PROGS = hello echo_server

all: $(addprefix $(OUT_QNX)/,$(PROGS))
host: $(addprefix $(OUT_HOST)/,$(PROGS))

$(OUT_QNX)/%: %.c | $(OUT_QNX)
	$(CC_QNX) $(CFLAGS) -o $@ $< -lsocket

$(OUT_HOST)/%: %.c | $(OUT_HOST)
	$(CC_HOST) $(CFLAGS) -o $@ $<

$(OUT_QNX) $(OUT_HOST):
	mkdir -p $@

clean:
	rm -rf out

.PHONY: all host clean
