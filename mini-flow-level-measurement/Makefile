# ============================================================================
# Makefile for mini-flow-level-measurement
# Part of mini-control-engineering-practice
# ============================================================================

CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2 -g -Iinclude
LDFLAGS = -lm

SRC = src/flow_measurement.c \
      src/level_measurement.c \
      src/flow_sensor_types.c \
      src/open_channel_flow.c \
      src/flow_calibration.c \
      src/flow_computation.c

TEST_SRC = tests/test_flow_level.c
TEST_BIN = test_flow_level

EXAMPLE_BINS = example_dp_flow_sizing example_tank_level example_open_channel

.PHONY: all test examples clean run-examples

all: $(TEST_BIN) examples

$(TEST_BIN): $(SRC) $(TEST_SRC) include/*.h
	$(CC) $(CFLAGS) -o $(TEST_BIN) $(SRC) $(TEST_SRC) $(LDFLAGS)

test: $(TEST_BIN)
	./$(TEST_BIN)

examples: $(EXAMPLE_BINS)

example_dp_flow_sizing: examples/example_dp_flow_sizing.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_dp_flow_sizing.c $(SRC) $(LDFLAGS)

example_tank_level: examples/example_tank_level.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_tank_level.c $(SRC) $(LDFLAGS)

example_open_channel: examples/example_open_channel.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_open_channel.c $(SRC) $(LDFLAGS)

run-examples: examples
	./example_dp_flow_sizing
	./example_tank_level
	./example_open_channel

clean:
	rm -f $(TEST_BIN) $(EXAMPLE_BINS)
	rm -f src/*.o tests/*.o
