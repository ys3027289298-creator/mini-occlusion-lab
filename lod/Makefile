CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: lod order_sim

lod: src/lod.c src/lod_core.h
	$(CC) $(CFLAGS) src/lod.c -o $@ -lm

order_sim: src/order_sim.c src/lod_core.h
	$(CC) $(CFLAGS) src/order_sim.c -o $@ -lm

test: lod order_sim
	./lod
	./order_sim

clean:
	rm -f lod order_sim
