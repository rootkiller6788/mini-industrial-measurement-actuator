# ============================================================================
# Makefile for mini-smart-instrument-hart-ff
# Part of mini-control-engineering-practice
# ============================================================================

CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2 -g -Iinclude
LDFLAGS = -lm

SRC = src/smart_instrument.c \
      src/hart_frame.c \
      src/hart_commands.c \
      src/ff_function_blocks.c \
      src/instrument_diagnostics.c \
      src/transducer_block.c \
      src/smart_calibration.c \
      src/device_description.c

TEST_SRC = tests/test_smart_instrument.c
TEST_BIN = test_smart_instrument

EXAMPLE_BINS = example_hart_demo example_ff_control_loop example_calibration

.PHONY: all test examples clean run-examples

all: $(TEST_BIN) examples

$(TEST_BIN): $(SRC) $(TEST_SRC) include/*.h
	$(CC) $(CFLAGS) -o $(TEST_BIN) $(SRC) $(TEST_SRC) $(LDFLAGS)

test: $(TEST_BIN)
	./$(TEST_BIN)

examples: $(EXAMPLE_BINS)

example_hart_demo: examples/example_hart_demo.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_hart_demo.c $(SRC) $(LDFLAGS)

example_ff_control_loop: examples/example_ff_control_loop.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_ff_control_loop.c $(SRC) $(LDFLAGS)

example_calibration: examples/example_calibration.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_calibration.c $(SRC) $(LDFLAGS)

run-examples: examples
	./example_hart_demo
	./example_ff_control_loop
	./example_calibration

clean:
	rm -f $(TEST_BIN) $(EXAMPLE_BINS)
	rm -f src/*.o tests/*.o
