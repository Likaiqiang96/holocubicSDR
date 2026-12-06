CC      ?= arm-linux-gnueabihf-gcc
CFLAGS  ?= -O2 -static -Wall
TARGETS  = cap ctl2 slog usbreset

all: $(TARGETS)

%: %.c
	$(CC) $(CFLAGS) -o $@ $<

clean:
	rm -f $(TARGETS)

.PHONY: all clean
