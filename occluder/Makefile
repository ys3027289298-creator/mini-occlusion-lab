CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: occluder

occluder: src/occluder.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: occluder
	./occluder

clean:
	rm -f occluder
