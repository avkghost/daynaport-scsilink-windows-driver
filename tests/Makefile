CC ?= cc
CFLAGS ?= -std=c89 -pedantic -Wall -Wextra -Werror

TEST ?= /tmp/daynaport_core_test

.PHONY: all test clean

all: $(TEST)

$(TEST): daynaport_core_test.c ../win10-11/shared/daynaport.h
	$(CC) $(CFLAGS) $< -o $@

test: $(TEST)
	$(TEST)

clean:
	rm -f $(TEST)
