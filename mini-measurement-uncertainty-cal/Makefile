CC = gcc
CFLAGS = -std=c11 -Wall -Wextra -O2 -I./include
LDFLAGS = -lm
SRCDIR = src
INCDIR = include
TESTDIR = tests
EXAMDIR = examples
BUILDDIR = build
SRCS = $(wildcard $(SRCDIR)/*.c)
OBJS = $(patsubst $(SRCDIR)/%.c,$(BUILDDIR)/%.o,$(SRCS))

.PHONY: default
default: $(OBJS)
	@echo All source files compiled successfully.
	@echo Run make test to run the test suite.

$(BUILDDIR):
	mkdir -p $(BUILDDIR)

$(BUILDDIR)/%.o: $(SRCDIR)/%.c | $(BUILDDIR)
	$(CC) $(CFLAGS) -c $< -o $@

.PHONY: test
test: $(BUILDDIR)/test_uncertainty
	./$(BUILDDIR)/test_uncertainty

$(BUILDDIR)/test_uncertainty: $(TESTDIR)/test_uncertainty.c $(SRCS) | $(BUILDDIR)
	$(CC) $(CFLAGS) -o $@ $(TESTDIR)/test_uncertainty.c $(SRCS) $(LDFLAGS)

.PHONY: examples
examples: $(BUILDDIR)/cal_budget $(BUILDDIR)/mc_validate $(BUILDDIR)/traceability

$(BUILDDIR)/cal_budget: $(EXAMDIR)/calibration_uncertainty_budget.c $(SRCS) | $(BUILDDIR)
	$(CC) $(CFLAGS) -o $@ $< $(SRCS) $(LDFLAGS)

$(BUILDDIR)/mc_validate: $(EXAMDIR)/monte_carlo_validation.c $(SRCS) | $(BUILDDIR)
	$(CC) $(CFLAGS) -o $@ $< $(SRCS) $(LDFLAGS)

$(BUILDDIR)/traceability: $(EXAMDIR)/multi_step_traceability.c $(SRCS) | $(BUILDDIR)
	$(CC) $(CFLAGS) -o $@ $< $(SRCS) $(LDFLAGS)

.PHONY: all
all: test examples

.PHONY: lines
lines:
	@echo include/ lines:
	@find $(INCDIR) -name '*.h' -exec cat {} + | wc -l
	@echo src/ lines:
	@find $(SRCDIR) -name '*.c' -exec cat {} + | wc -l
	@echo Total include+src:
	@find $(INCDIR) $(SRCDIR) \( -name '*.h' -o -name '*.c' \) -exec cat {} + | wc -l

.PHONY: clean
clean:
	rm -rf $(BUILDDIR)

.PHONY: help
help:
	@echo Targets: default test examples all lines clean
