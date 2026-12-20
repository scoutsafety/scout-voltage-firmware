CC ?= cc
CFLAGS = -std=gnu11 -Wall -Wextra -Werror -I src
OUT = build/test_wake

test: $(OUT)
	./$(OUT)
	./$(OUT) --guard
	./$(OUT) --kick

$(OUT): tests/test_wake.c src/board/scout/wake.h
	@mkdir -p build
	$(CC) $(CFLAGS) tests/test_wake.c -o $(OUT)

clean:
	rm -rf build

.PHONY: test clean
