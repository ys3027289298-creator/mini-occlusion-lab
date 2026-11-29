CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: handoff

handoff: src/handoff.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: handoff
	./handoff

clean:
	rm -f handoff
