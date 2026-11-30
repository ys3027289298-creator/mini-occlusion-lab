CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra -D_GNU_SOURCE
PY ?= python3 -I

all: occ

occ: src/occ.c
	$(CC) $(CFLAGS) $< -o $@ -lm -lpthread

test: occ
	$(PY) verify.py | tee ../artifacts/bench/verify.txt

decide: occ
	$(PY) decide.py | tee ../artifacts/bench/decision.txt

run: occ
	./occ --mode sync

clean:
	rm -f occ
