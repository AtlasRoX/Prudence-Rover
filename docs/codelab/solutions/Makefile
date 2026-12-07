# Solutions to the codelab's "Try next" exercises.
# Needs the QNX SDP environment: source ~/qnx800/qnxsdp-env.sh
CC     = qcc -Vgcc_ntox86_64
CFLAGS = -O2 -Wall -Wextra
PROGS  = motor_gate_one_writer

all: $(PROGS)

%: %.c ../src/codelab.h
	$(CC) $(CFLAGS) -o $@ $< -lm

clean:
	rm -f $(PROGS)

.PHONY: all clean
