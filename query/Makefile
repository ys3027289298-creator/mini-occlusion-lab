CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: query

query: src/query.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: query
	./query

clean:
	rm -f query
