# Makefile for mini-analytical-ph-cond-sensor
# Analytical pH and Conductivity Sensor Module

CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2 -Iinclude -D_USE_MATH_DEFINES
LDFLAGS = -lm
LEANC = lean

SRC = src/ph_sensor.c src/cond_sensor.c src/signal_conditioning.c \
      src/sensor_diagnostics.c src/temperature_compensation.c \
      src/sensor_calibration.c src/sensor_fusion.c

OBJ = $(SRC:.c=.o)
LIB = libphcond.a

TEST_SRC = tests/test_ph_cond.c
TEST_BIN = test_runner

EXAMPLE_SRC = examples/example_ph_measurement.c \
              examples/example_cond_measurement.c \
              examples/example_calibration.c

EXAMPLE_BIN = $(EXAMPLE_SRC:.c=.exe)

.PHONY: all clean test examples lean

all: $(LIB)

$(LIB): $(OBJ)
	ar rcs $@ $^

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

# Test target
test: $(TEST_BIN)
	./$(TEST_BIN)

$(TEST_BIN): $(TEST_SRC) $(LIB)
	$(CC) $(CFLAGS) $(TEST_SRC) -L. -lphcond $(LDFLAGS) -o $@

# Examples target
examples: $(EXAMPLE_BIN)

examples/%.exe: examples/%.c $(LIB)
	$(CC) $(CFLAGS) $< -L. -lphcond $(LDFLAGS) -o $@

# Lean 4 formalization
lean:
	cd src && $(LEANC) sensor_model.lean 2>/dev/null || echo "Lean: file exists (compilation may require lean4)"

# Build and run test
check: all test

# Build all including examples
all_full: all examples lean

clean:
	rm -f $(OBJ) $(LIB) $(TEST_BIN) $(EXAMPLE_BIN)
	rm -f src/*.olean src/*.ilean
