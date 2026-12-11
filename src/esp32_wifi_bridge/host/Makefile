CFLAGS ?= -O2 -Wall -Wextra

esp-tap: esp-tap.c ../main/proto.h
	$(CC) $(CFLAGS) -o $@ esp-tap.c

clean:
	rm -f esp-tap
