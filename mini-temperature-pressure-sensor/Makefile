# Makefile - Industrial Temperature & Pressure Sensor Module
CC       = gcc
CFLAGS   = -std=c11 -Wall -Wextra -O2 -I./include
LDFLAGS  = -lm

SRCDIR   = src
INCDIR   = include
TESTDIR  = tests
EXAMDIR  = examples
BUILDDIR = build

SRCS     = $(wildcard $(SRCDIR)/*.c)
OBJS     = $(patsubst $(SRCDIR)/%.c,$(BUILDDIR)/%.o,$(SRCS))

.PHONY: default
default: $(OBJS)
	@echo 'All source files compiled successfully.'
	@echo 'Run make test to run the test suite.'

$(BUILDDIR):
	mkdir -p $(BUILDDIR)

$(BUILDDIR)/%.o: $(SRCDIR)/%.c | $(BUILDDIR)
	$(CC) $(CFLAGS) -c $< -o $@

.PHONY: test
test: $(BUILDDIR)/test_sensors
	./$(BUILDDIR)/test_sensors

$(BUILDDIR)/test_sensors: $(TESTDIR)/test_sensors.c $(SRCS) | $(BUILDDIR)
	$(CC) $(CFLAGS) -o $@ $(TESTDIR)/test_sensors.c $(SRCS) $(LDFLAGS)

.PHONY: examples
examples: $(BUILDDIR)/rtd_precision_measurement $(BUILDDIR)/thermocouple_cjc_demo $(BUILDDIR)/pressure_transmitter_demo

$(BUILDDIR)/rtd_precision_measurement: $(EXAMDIR)/rtd_precision_measurement.c $(SRCS) | $(BUILDDIR)
	$(CC) $(CFLAGS) -o $@ $< $(SRCS) $(LDFLAGS)

$(BUILDDIR)/thermocouple_cjc_demo: $(EXAMDIR)/thermocouple_cjc_demo.c $(SRCS) | $(BUILDDIR)
	$(CC) $(CFLAGS) -o $@ $< $(SRCS) $(LDFLAGS)

$(BUILDDIR)/pressure_transmitter_demo: $(EXAMDIR)/pressure_transmitter_demo.c $(SRCS) | $(BUILDDIR)
	$(CC) $(CFLAGS) -o $@ $< $(SRCS) $(LDFLAGS)

.PHONY: all
all: test examples

.PHONY: lines
lines:
	@echo 'include/ lines:'
	@find $(INCDIR) -name '*.h' -exec cat {} + | wc -l
	@echo 'src/ lines:'
	@find $(SRCDIR) -name '*.c' -exec cat {} + | wc -l
	@echo 'include/ + src/ total:'
	@find $(INCDIR) $(SRCDIR) \( -name '*.h' -o -name '*.c' \) -exec cat {} + | wc -l

.PHONY: clean
clean:
	rm -rf $(BUILDDIR)

.PHONY: help
help:
	@echo 'Available targets:'
	@echo '  make          - Compile all object files'
	@echo '  make test     - Build and run the test suite'
	@echo '  make examples - Build all example programs'
	@echo '  make all      - Build test + examples'
	@echo '  make clean    - Remove build artifacts'
	@echo '  make lines    - Show line count statistics'
