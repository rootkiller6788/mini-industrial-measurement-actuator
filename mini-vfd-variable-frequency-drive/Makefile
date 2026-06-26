CC = gcc
CFLAGS = -Wall -Wextra -std=c11 -O2 -g
INCLUDES = -Iinclude
LDFLAGS = -lm

SRCDIR = src
INCDIR = include
TESTDIR = tests
EXAMPLEDIR = examples
BUILDDIR = build

SRCS = $(wildcard $(SRCDIR)/*.c)
OBJS = $(patsubst $(SRCDIR)/%.c, $(BUILDDIR)/%.o, $(SRCS))

.PHONY: all
all: lib

$(BUILDDIR):
	mkdir -p $(BUILDDIR)

$(BUILDDIR)/%.o: $(SRCDIR)/%.c | $(BUILDDIR)
	$(CC) $(CFLAGS) $(INCLUDES) -c $< -o $@

$(BUILDDIR)/libvfd.a: $(OBJS)
	ar rcs $@ $^

lib: $(BUILDDIR)/libvfd.a

test: lib $(TESTDIR)/test_vfd.c
	$(CC) $(CFLAGS) $(INCLUDES) $(TESTDIR)/test_vfd.c -L$(BUILDDIR) -lvfd $(LDFLAGS) -o $(BUILDDIR)/test_vfd
	./$(BUILDDIR)/test_vfd

examples: lib $(EXAMPLEDIR)/example_pump.c $(EXAMPLEDIR)/example_fan.c $(EXAMPLEDIR)/example_conveyor.c
	$(CC) -Wall -std=c11 -O2 -g $(INCLUDES) $(EXAMPLEDIR)/example_pump.c -L$(BUILDDIR) -lvfd $(LDFLAGS) -o $(BUILDDIR)/example_pump
	$(CC) -Wall -std=c11 -O2 -g $(INCLUDES) $(EXAMPLEDIR)/example_fan.c -L$(BUILDDIR) -lvfd $(LDFLAGS) -o $(BUILDDIR)/example_fan
	$(CC) -Wall -std=c11 -O2 -g $(INCLUDES) $(EXAMPLEDIR)/example_conveyor.c -L$(BUILDDIR) -lvfd $(LDFLAGS) -o $(BUILDDIR)/example_conveyor

lines:
	@echo "include/ lines: $$(cat $(INCDIR)/*.h | wc -l)"
	@echo "src/ lines:     $$(cat $(SRCDIR)/*.c | wc -l)"
	@echo "Total:          $$(cat $(INCDIR)/*.h $(SRCDIR)/*.c | wc -l)"

clean:
	rm -rf $(BUILDDIR)

rebuild: clean all test
