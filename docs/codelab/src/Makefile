# Codelab programs. Needs the QNX SDP environment: source ~/qnx800/qnxsdp-env.sh
CC     = qcc -Vgcc_ntox86_64
CFLAGS = -O2 -Wall -Wextra
PROGS  = motor_gate driver rogue

all: $(PROGS)

%: %.c codelab.h
	$(CC) $(CFLAGS) -o $@ $< -lm

clean:
	rm -f $(PROGS)

.PHONY: all clean
