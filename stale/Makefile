CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: stale

stale: src/stale.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: stale
	./stale

clean:
	rm -f stale
