# ============================================================================
# Makefile for mini-control-valve-positioner
# Part of mini-control-engineering-practice
# Submodule of 0. mini-industrial-measurement-actuator
# ============================================================================

CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2 -g -Iinclude
LDFLAGS = -lm

SRC = src/valve_positioner.c \
      src/valve_characteristics.c \
      src/position_control.c \
      src/positioner_diagnostics.c \
      src/i_to_p_converter.c \
      src/positioner_calibration.c

TEST_SRC = tests/test_valve_positioner.c
TEST_BIN = test_valve_positioner

EXAMPLE_BINS = example_valve_sizing example_position_control example_auto_calibration

.PHONY: all test examples clean run-examples check

all: $(TEST_BIN) examples

$(TEST_BIN): $(SRC) $(TEST_SRC) include/*.h
	$(CC) $(CFLAGS) -o $(TEST_BIN) $(SRC) $(TEST_SRC) $(LDFLAGS)

test: $(TEST_BIN)
	./$(TEST_BIN)

examples: $(EXAMPLE_BINS)

example_valve_sizing: examples/example_valve_sizing.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_valve_sizing.c $(SRC) $(LDFLAGS)

example_position_control: examples/example_position_control.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_position_control.c $(SRC) $(LDFLAGS)

example_auto_calibration: examples/example_auto_calibration.c $(SRC) include/*.h
	$(CC) $(CFLAGS) -o $@ examples/example_auto_calibration.c $(SRC) $(LDFLAGS)

run-examples: examples
	./example_valve_sizing
	./example_position_control
	./example_auto_calibration

# Safety checks per SKILL.md §10
check:
	@echo "=== Filler Pattern Scan ==="
	@grep -rn "_fn" --include="*.c" --include="*.h" . | grep -E "_fn[0-9]" || true
	@grep -rn "_aux" --include="*.c" --include="*.h" . | grep -E "_aux[0-9]" || true
	@grep -rn "_ext" --include="*.c" --include="*.h" . | grep -E "_ext[0-9]" || true
	@grep -rn "algorithm variant" --include="*.c" . || true
	@grep -rn "auxiliary function" --include="*.c" . || true
	@grep -rn "extension point" --include="*.c" . || true
	@grep -rn "supplemental assert" --include="*.c" . || true
	@grep -rn "by trivial" --include="*.lean" . || true
	@grep -rn "\bsorry\b" --include="*.lean" . || true
	@grep -rn "traceability_matrix.*:=\s*\[\]" --include="*.lean" . || true
	@echo "=== Stub Detection (<200 byte .c files) ==="
	@find . -name "*.c" -size -200c -exec echo "SUSPECT: {}" \;
	@echo "=== TODO/FIXME/stub/placeholder Scan ==="
	@grep -rn "TODO\|FIXME\|stub\|placeholder" --include="*.c" --include="*.h" --include="*.lean" . || true
	@echo "=== Line Count (include/ + src/) ==="
	@echo -n "Total lines: "
	@find . \( -path "*/include/*.h" -o -path "*/src/*.c" -o -path "*/src/*.lean" \) -exec cat {} + | wc -l

clean:
	rm -f $(TEST_BIN) $(EXAMPLE_BINS)
	rm -f src/*.o tests/*.o tests/*.exe
