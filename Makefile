CFLAGS ?= -O2 -g -Wall -Wextra
CFLAGS += -fPIC -fvisibility=hidden -pthread

libj2534_sm2.so: sm2.c j2534.h
	$(CC) $(CFLAGS) -shared -o $@ sm2.c -pthread

install: libj2534_sm2.so
	install -Dm755 libj2534_sm2.so ~/.passthru/libj2534_sm2.so
	install -Dm644 sm2.json ~/.passthru/sm2.json

clean:
	rm -f libj2534_sm2.so
