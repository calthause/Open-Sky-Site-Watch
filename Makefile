CC ?= gcc
CFLAGS ?= -O2 -Wall -Wextra -std=gnu11
CPPFLAGS += $(shell pkg-config --cflags librtlsdr)
LDLIBS += $(shell pkg-config --libs librtlsdr) -pthread -lm

.PHONY: all test clean install

all: site-watch

site-watch: site-watch.c
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ site-watch.c $(LDLIBS)

test: site-watch
	./site-watch --self-test

clean:
	rm -f site-watch

install:
	./install-autostart.sh
