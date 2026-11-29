CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: cost

cost: src/cost.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: cost
	./cost

clean:
	rm -f cost
