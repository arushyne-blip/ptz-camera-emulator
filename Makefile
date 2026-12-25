# Copyright (C) 2026 t.mizukami -- GPL-3.0-or-later
CC ?= cc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra
LDLIBS = -lm -pthread

ptz_emulator: ptz_emulator.c
	$(CC) $(CFLAGS) -o $@ $< $(LDLIBS)

clean:
	rm -f ptz_emulator

.PHONY: clean
