CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: chunk

chunk: src/chunk.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: chunk
	./chunk

clean:
	rm -f chunk
