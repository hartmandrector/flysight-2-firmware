# tests/Makefile
CC = gcc
CFLAGS = -Wall -Wextra -std=c99 -g -I../FlySight -I../Core/Inc
LDFLAGS = -lm

# targets
TEST_TIME = test_time
TEST_PPS_LABEL = test_pps_label

all: $(TEST_TIME) $(TEST_PPS_LABEL)

# Test time normalization
$(TEST_TIME): test_time.c
	$(CC) $(CFLAGS) -o $(TEST_TIME) test_time.c

# Test PPS edge labelling from NAV-PVT
$(TEST_PPS_LABEL): test_pps_label.c ../FlySight/pps_label.h
	$(CC) $(CFLAGS) -o $(TEST_PPS_LABEL) test_pps_label.c

run_test: $(TEST_TIME) $(TEST_PPS_LABEL)
	./$(TEST_TIME)
	./$(TEST_PPS_LABEL)

clean:
	rm -f $(TEST_TIME) $(TEST_PPS_LABEL)

.PHONY: all run_test clean