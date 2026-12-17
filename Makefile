CC ? = cc CFLAGS ? = -std = c11 - Wall - Wextra DIM ? = 10

                                                      CPPFLAGS += -DDIMENSIONS = $(DIM) LDLIBS +=
                                                      -lm

                                                          SIMULATION_SOURCES
                                                    : = $(wildcard simulation/*.c)

.PHONY: all test bench test_san clean

all: robot

robot: main.c drawing/graphics.c $(SIMULATION_SOURCES) heap.c
	$(CC) $(CPPFLAGS) $(CFLAGS) $^ $(shell pkg-config --cflags --libs sdl2) $(LDLIBS) -o $@
	./robot

test_runner: tests/test_main.c $(SIMULATION_SOURCES) heap.c map-gen/map_gen.c tests/graphics_stub.c
	$(CC) $(CPPFLAGS) $(CFLAGS) -DVERIFY $^ $(LDLIBS) -o $@

test_map_gen_runner: tests/test_map_gen.c map-gen/map_gen.c
	$(CC) $(CPPFLAGS) $(CFLAGS) $^ $(LDLIBS) -o $@

test: test_runner test_map_gen_runner
	./test_runner
	./test_map_gen_runner

bench_runner: bench/bench.c $(SIMULATION_SOURCES) heap.c tests/graphics_stub.c
	$(CC) $(CPPFLAGS) $(CFLAGS) $^ $(LDLIBS) -o $@

bench: bench_runner

test_san: test_san_main test_san_map_gen
	./test_san_main
	./test_san_map_gen

test_san_main: tests/test_main.c $(SIMULATION_SOURCES) heap.c map-gen/map_gen.c tests/graphics_stub.c
	$(CC) $(CPPFLAGS) $(CFLAGS) -DVERIFY -DTEST_TIMEOUT=120 -g -fsanitize=address,undefined -fno-omit-frame-pointer $^ $(LDLIBS) -o $@

test_san_map_gen: tests/test_map_gen.c map-gen/map_gen.c
	$(CC) $(CPPFLAGS) $(CFLAGS) -DTEST_TIMEOUT=120 -g -fsanitize=address,undefined -fno-omit-frame-pointer $^ $(LDLIBS) -o $@

clean:
	rm -f robot test_runner test_map_gen_runner test_san test_san_main test_san_map_gen bench_runner
