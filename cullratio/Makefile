CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra

all: cullratio

cullratio: src/cullratio.c
	$(CC) $(CFLAGS) $< -o $@ -lm

test: cullratio
	./cullratio

report: cullratio
	./cullratio --report

clean:
	rm -f cullratio
