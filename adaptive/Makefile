CC      ?= gcc
CFLAGS  ?= -O2 -std=c11 -Wall -Wextra -Iinclude
LDLIBS  ?= -lm

BIN := build/test
REPLAY := build/replay

all: $(BIN) $(REPLAY)

$(BIN): src/test.c src/adaptive.c include/adaptive.h
	@mkdir -p build
	$(CC) $(CFLAGS) src/test.c src/adaptive.c -o $@ $(LDLIBS)

$(REPLAY): tools/replay.c src/adaptive.c include/adaptive.h
	@mkdir -p build
	$(CC) $(CFLAGS) tools/replay.c src/adaptive.c -o $@ $(LDLIBS)

test: $(BIN)
	./$(BIN)

# regenerate the verification data and plot; needs python3 + matplotlib
verify: $(REPLAY)
	@mkdir -p data
	./$(REPLAY) > data/scenes.csv
	python3 tools/plot_verify.py data/scenes.csv data/verify.png
	python3 tools/summarize.py data/scenes.csv

clean:
	rm -rf build data

.PHONY: all test verify clean
