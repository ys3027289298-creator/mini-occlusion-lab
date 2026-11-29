CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: frustum

frustum: src/frustum.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: frustum
	./frustum

clean:
	rm -f frustum
