CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: smallobj

smallobj: src/smallobj.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: smallobj
	./smallobj

clean:
	rm -f smallobj
