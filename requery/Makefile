CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: requery

requery: src/requery.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: requery
	./requery

clean:
	rm -f requery
