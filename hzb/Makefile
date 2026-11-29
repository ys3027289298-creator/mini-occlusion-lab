CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: hzb

hzb: src/hzb.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: hzb
	./hzb

clean:
	rm -f hzb
