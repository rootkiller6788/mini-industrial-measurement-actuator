CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2 -g -Iinclude
LDFLAGS = -lm
AR = ar
ARFLAGS = rcs

SRC = src/pneumatic_actuator.c       src/hydraulic_actuator.c       src/actuator_sizing.c       src/actuator_dynamics.c       src/valve_actuator.c       src/actuator_control.c
OBJ = $(SRC:.c=.o)
LIB = libactuator.a

TEST_SRC = tests/test_pneumatic.c            tests/test_hydraulic.c            tests/test_sizing.c            tests/test_dynamics.c
TEST_BIN = $(TEST_SRC:.c=)

EXAMPLE_SRC = examples/example_cylinder_sizing.c               examples/example_valve_actuator.c               examples/example_hydraulic_press.c
EXAMPLE_BIN = $(EXAMPLE_SRC:.c=)

.PHONY: all clean test examples lib

all: lib test examples

lib: $(LIB)

$(LIB): $(OBJ)
	$(AR) $(ARFLAGS) $@ $^
	@echo "[OK] Library built"

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

tests/%: tests/%.c $(LIB)
	$(CC) $(CFLAGS) $< -L. -lactuator $(LDFLAGS) -o $@

test: $(TEST_BIN)
	@for t in $(TEST_BIN); do ./$$t || exit 1; done
	@echo "[OK] All tests passed"

examples/%: examples/%.c $(LIB)
	$(CC) $(CFLAGS) $< -L. -lactuator $(LDFLAGS) -o $@

examples: $(EXAMPLE_BIN)

clean:
	rm -f $(OBJ) $(LIB) $(TEST_BIN) $(EXAMPLE_BIN)

quick: lib
