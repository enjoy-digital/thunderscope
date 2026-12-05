# Thunderscope-LiteX host software.
#
# make            : library (libthunderscope.a/.so), tools.
# make check      : C tests on the simulated device.
# make install    : library, header, pkg-config file and tools to $(PREFIX).

# Driver/device name: /dev/$(LITEPCIE_NAME)N devices.
LITEPCIE_NAME ?= litepcie
PREFIX        ?= /usr/local

CFLAGS  = -O2 -Wall -Wextra -Wno-unused-parameter -g -I../kernel -Iliblitepcie -Ilibthunderscope -MMD -fPIC \
          -DLITEPCIE_NAME=\"$(LITEPCIE_NAME)\"
LDFLAGS = -g
LDLIBS  = -lm -lpthread
CC      = $(CROSS_COMPILE)gcc
AR      = ar

LITEPCIE_OBJS = liblitepcie/litepcie_dma.o liblitepcie/litepcie_flash.o liblitepcie/litepcie_helpers.o
TS_OBJS       = libthunderscope/ts_core.o libthunderscope/ts_pcie.o libthunderscope/ts_sim.o

LIBS  = libthunderscope/libthunderscope.a libthunderscope/libthunderscope.so
PROGS = $(patsubst %.c,%,$(wildcard thunderscope_*.c)) litepcie_util litepcie_test
TESTS = tests/test_lib

all: $(LIBS) $(PROGS)

liblitepcie/liblitepcie.a: $(LITEPCIE_OBJS)
	$(AR) rcs $@ $^

# libthunderscope embeds liblitepcie: a single library to link with.
libthunderscope/libthunderscope.a: $(TS_OBJS) $(LITEPCIE_OBJS)
	$(AR) rcs $@ $^

libthunderscope/libthunderscope.so: $(TS_OBJS) $(LITEPCIE_OBJS)
	$(CC) -shared $(LDFLAGS) -o $@ $^ $(LDLIBS)

thunderscope_%: thunderscope_%.o libthunderscope/libthunderscope.a
	$(CC) $(LDFLAGS) -o $@ $^ $(LDLIBS)

litepcie_util: litepcie_util.o liblitepcie/liblitepcie.a
	$(CC) $(LDFLAGS) -o $@ $^ $(LDLIBS)

litepcie_test: litepcie_test.o liblitepcie/liblitepcie.a
	$(CC) $(LDFLAGS) -o $@ $^ $(LDLIBS)

tests/%: tests/%.o libthunderscope/libthunderscope.a
	$(CC) $(LDFLAGS) -o $@ $^ $(LDLIBS)

check: all $(TESTS)
	@for t in $(TESTS); do echo "== $$t"; ./$$t || exit 1; done
	./tests/test_tools.sh

install: all
	install -d $(DESTDIR)$(PREFIX)/lib/pkgconfig $(DESTDIR)$(PREFIX)/include $(DESTDIR)$(PREFIX)/bin
	install -m 644 libthunderscope/libthunderscope.a  $(DESTDIR)$(PREFIX)/lib
	install -m 755 libthunderscope/libthunderscope.so $(DESTDIR)$(PREFIX)/lib
	install -m 644 libthunderscope/thunderscope.h     $(DESTDIR)$(PREFIX)/include
	sed "s|@PREFIX@|$(PREFIX)|" libthunderscope/thunderscope.pc.in > $(DESTDIR)$(PREFIX)/lib/pkgconfig/thunderscope.pc
	install -m 755 $(filter thunderscope_%,$(PROGS)) $(DESTDIR)$(PREFIX)/bin

clean:
	rm -f $(PROGS) $(TESTS) *.o *.a *.d *~ */*.a */*.so */*.o */*.d

%.o: %.c
	$(CC) -c $(CFLAGS) -o $@ $<

.PRECIOUS: %.o tests/%.o

-include $(wildcard *.d */*.d)
