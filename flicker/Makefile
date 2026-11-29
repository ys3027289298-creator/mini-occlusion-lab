CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: flicker

flicker: src/flicker.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: flicker
	./flicker

clean:
	rm -f flicker
