CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: cullcost

cullcost: src/main.c src/core.c src/bench.c src/core.h
	$(CC) $(CFLAGS) src/main.c src/core.c src/bench.c -o $@ -lm

test: cullcost
	./cullcost

clean:
	rm -f cullcost
