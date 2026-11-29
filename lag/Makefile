CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: lag

lag: src/lag.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: lag
	./lag

clean:
	rm -f lag
