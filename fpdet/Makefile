CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: fpdet

fpdet: src/fpdet.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: fpdet
	./fpdet

clean:
	rm -f fpdet
