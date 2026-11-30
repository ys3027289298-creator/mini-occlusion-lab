CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: dres

dres: src/dres.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: dres
	./dres

clean:
	rm -f dres
