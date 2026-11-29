#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "../constants.h"
#include "../heap.h"
#include "../simulation/dstar.h"
#include "../simulation/grid.h"
#include "../simulation/planner.h"
#include "../simulation/robot.h"

#ifndef TEST_TIMEOUT
#define TEST_TIMEOUT 30
#endif

#define CHECK(condition)                                                                           \
    do {                                                                                           \
        if (!(condition)) {                                                                        \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #condition);          \
            exit(EXIT_FAILURE);                                                                    \
        }                                                                                          \
    } while (0)

static void watchdog_start(void) {
    alarm(TEST_TIMEOUT);
}

static void watchdog_stop(void) {
    alarm(0);
}

static void map_from_ascii(const char rows[DIMENSIONS][DIMENSIONS + 1],
                           int map[DIMENSIONS][DIMENSIONS], Robot *robot) {
    int homeX = -1;
    int homeY = -1;

    for (int y = 0; y < DIMENSIONS; y++) {
        for (int x = 0; x < DIMENSIONS; x++) {
            char cell = rows[y][x];
            if (cell == '#') {
                map[x][y] = 0;
            } else if (cell == '.') {
                map[x][y] = 2;
            } else if (cell == 'H') {
                CHECK(homeX < 0);
                homeX = x;
                homeY = y;
                map[x][y] = 1;
            } else if (cell >= '1' && cell <= '9') {
                map[x][y] = cell - '0' + 2;
            } else {
                CHECK(0 && "invalid ASCII map character");
            }
        }
    }

    CHECK(homeX >= 0);
    initRobot(robot, homeX * SQUARE_SIDE_LENGTH, homeY * SQUARE_SIDE_LENGTH, DIRECTION_EAST);
}

static void set_ascii_cell(char rows[DIMENSIONS][DIMENSIONS + 1], int x, int y, char value) {
    rows[y][x] = value;
}

static int count_ground_truth_markers(int map[DIMENSIONS][DIMENSIONS]) {
    int total = 0;
    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            if (map[x][y] >= 3) {
                total += map[x][y] - 2;
            }
        }
    }
    return total;
}

static void run_marker_mission(char rows[DIMENSIONS][DIMENSIONS + 1]) {
    int map[DIMENSIONS][DIMENSIONS];
    Robot robot;
    Mission mission = {.energy = ENERGY_DEFAULT};

    map_from_ascii(rows, map, &robot);
    int initialMarkerTotal = count_ground_truth_markers(map);
    CHECK(exploreAndReturn(&robot, map, &mission));
    CHECK(count_ground_truth_markers(map) == 0);
    CHECK(mission.delivered == initialMarkerTotal);
    CHECK(mission.energy == ENERGY_DEFAULT - mission.steps);
}

static void initialize_ascii_map(char rows[DIMENSIONS][DIMENSIONS + 1]) {
    for (int y = 0; y < DIMENSIONS; y++) {
        for (int x = 0; x < DIMENSIONS; x++) {
            rows[y][x] = '.';
        }
        rows[y][DIMENSIONS] = '\0';
    }
}

static void test_smoke(void) {
    watchdog_start();
    CHECK(1 == 1);
    watchdog_stop();
}

static int compare_ints(const void *left, const void *right) {
    int a = *(const int *)left;
    int b = *(const int *)right;
    return (a > b) - (a < b);
}

static void test_heap_push_pop_and_free(void) {
    MinHeap heap;
    heap_init(&heap, 2, sizeof(int), compare_ints);
    CHECK(heap_empty(&heap));

    int values[] = {42, 7, 19};
    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); i++) {
        heap_push(&heap, &values[i]);
    }

    CHECK(*(const int *)heap_peek(&heap) == 7);
    int popped;
    heap_pop(&heap, &popped);
    CHECK(popped == 7);
    heap_pop(&heap, &popped);
    CHECK(popped == 19);
    heap_pop(&heap, &popped);
    CHECK(popped == 42);
    CHECK(heap_empty(&heap));
    heap_free(&heap);
}

static void test_grid_operations(void) {
    int map[DIMENSIONS][DIMENSIONS];
    initGrid(map);

    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            CHECK(map[x][y] == 2);
        }
    }

    addObstacle(map, 1, 2);
    addMarker(map, 3, 4);
    addMarker(map, 3, 4);
    addHome(map, 5, 6);
    CHECK(map[1][2] == 0);
    CHECK(map[3][4] == 4);
    CHECK(map[5][6] == 1);
}

static void test_belief_initialization(void) {
    Belief belief;
    belief_init(&belief);

    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            CHECK(belief.cell[x][y] == UNKNOWN);
            CHECK(belief.markers[x][y] == 0);
        }
    }
}

static void test_robot_movement_and_markers(void) {
    int map[DIMENSIONS][DIMENSIONS];
    Robot robot;
    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            map[x][y] = 2;
        }
    }

    initRobot(&robot, 2 * SQUARE_SIDE_LENGTH, 2 * SQUARE_SIDE_LENGTH, DIRECTION_EAST);
    CHECK(!robot.isCarryingMarker);
    CHECK(canForward(&robot, map));
    right(&robot, map);
    CHECK(robot.direction == DIRECTION_SOUTH);
    CHECK(canForward(&robot, map));
    forward(&robot, map);
    CHECK(robot.xP == 2 * SQUARE_SIDE_LENGTH);
    CHECK(robot.yP == 3 * SQUARE_SIDE_LENGTH);

    map[2][4] = 0;
    CHECK(!canForward(&robot, map));
    map[2][4] = 3;
    CHECK(canForward(&robot, map));
    forward(&robot, map);
    CHECK(atMarker(&robot, map));

    left(&robot, map);
    CHECK(robot.direction == DIRECTION_EAST);
}

static void test_dstar_queue_lazy_deletion(void) {
    DStar ds;
    Belief belief;
    Point first = {1, 2};
    Point second = {3, 4};
    Key infinite = {INT_MAX, INT_MAX};

    belief_init(&belief);
    dstar_init(&ds, &belief);
    CHECK(key_compare((Key){1, 2}, (Key){1, 3}) < 0);
    CHECK(key_compare((Key){2, 0}, (Key){1, INT_MAX}) > 0);
    CHECK(key_compare(queue_top_key(&ds), infinite) == 0);

    queue_insert(&ds, first, (Key){5, 0});
    queue_insert(&ds, second, (Key){3, 1});
    queue_insert(&ds, first, (Key){1, 4});
    queue_remove(&ds, second);

    CHECK(key_compare(queue_top_key(&ds), (Key){1, 4}) == 0);
    Point top = queue_top_point(&ds);
    CHECK(top.x == first.x && top.y == first.y);
    Point popped = queue_pop(&ds);
    CHECK(popped.x == first.x && popped.y == first.y);
    CHECK(key_compare(queue_top_key(&ds), infinite) == 0);
    dstar_free(&ds);
}

static void test_observe_updates_belief_and_markers(void) {
    int map[DIMENSIONS][DIMENSIONS];
    Belief belief;
    Robot robot;
    const int x = DIMENSIONS / 2;
    const int y = DIMENSIONS / 2;

    for (int mapX = 0; mapX < DIMENSIONS; mapX++) {
        for (int mapY = 0; mapY < DIMENSIONS; mapY++) {
            map[mapX][mapY] = 2;
        }
    }

    map[x][y] = 1;
    map[x + 1][y] = 5;
    map[x][y - 1] = 3;
    map[x][y + 1] = 2;
    map[x + 1][y - 1] = 0;
    map[x + 1][y + 1] = 4;

    belief_init(&belief);
    initRobot(&robot, x * SQUARE_SIDE_LENGTH, y * SQUARE_SIDE_LENGTH, DIRECTION_EAST);
    observe(&robot, map, &belief);

    for (int mapX = 0; mapX < DIMENSIONS; mapX++) {
        for (int mapY = 0; mapY < DIMENSIONS; mapY++) {
            if (belief.cell[mapX][mapY] == BLOCKED) {
                CHECK(map[mapX][mapY] == 0);
            }
            if (belief.cell[mapX][mapY] == FREE) {
                CHECK(map[mapX][mapY] != 0);
            }
        }
    }

    CHECK(belief.cell[x][y] == FREE);
    CHECK(belief.cell[x + 1][y] == FREE);
    CHECK(belief.cell[x][y - 1] == FREE);
    CHECK(belief.cell[x][y + 1] == FREE);
    CHECK(belief.cell[x + 1][y - 1] == BLOCKED);
    CHECK(belief.cell[x + 1][y + 1] == FREE);
    CHECK(belief.cell[x - 1][y] == UNKNOWN);

    CHECK(belief.markers[x][y] == 0);
    CHECK(belief.markers[x + 1][y] == 3);
    CHECK(belief.markers[x][y - 1] == 1);
    CHECK(belief.markers[x][y + 1] == 0);
    CHECK(belief.markers[x + 1][y - 1] == 0);
    CHECK(belief.markers[x + 1][y + 1] == 2);
    CHECK(belief.markers[x - 1][y] == 0);
}

static void test_stacked_markers(void) {
    char rows[DIMENSIONS][DIMENSIONS + 1];
    initialize_ascii_map(rows);
    set_ascii_cell(rows, DIMENSIONS / 2, DIMENSIONS / 2, 'H');
    set_ascii_cell(rows, DIMENSIONS / 2 + 1, DIMENSIONS / 2, '3');

    watchdog_start();
    run_marker_mission(rows);
    watchdog_stop();
}

static void test_visible_marker_off_frontier_path(void) {
    char rows[DIMENSIONS][DIMENSIONS + 1];
    initialize_ascii_map(rows);
    set_ascii_cell(rows, DIMENSIONS / 2, DIMENSIONS / 2, 'H');
    set_ascii_cell(rows, DIMENSIONS / 2, DIMENSIONS / 2 - 1, '1');

    watchdog_start();
    run_marker_mission(rows);
    watchdog_stop();
}

static void test_observe_respects_grid_edges(void) {
    int map[DIMENSIONS][DIMENSIONS];
    Belief belief;
    Robot robot;

    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            map[x][y] = 2;
        }
    }
    map[1][0] = 0;
    map[0][1] = 4;

    belief_init(&belief);
    initRobot(&robot, 0, 0, DIRECTION_EAST);
    observe(&robot, map, &belief);

    CHECK(belief.cell[0][0] == FREE);
    CHECK(belief.cell[1][0] == BLOCKED);
    CHECK(belief.cell[0][1] == FREE);
    CHECK(belief.markers[0][1] == 2);
    CHECK(belief.cell[DIMENSIONS - 1][DIMENSIONS - 1] == UNKNOWN);
}

static void test_open_map_without_markers(void) {
    char rows[DIMENSIONS][DIMENSIONS + 1];
    initialize_ascii_map(rows);
    set_ascii_cell(rows, 0, 0, 'H');

    watchdog_start();
    run_marker_mission(rows);
    watchdog_stop();
}

static void test_marker_on_edge(void) {
    char rows[DIMENSIONS][DIMENSIONS + 1];
    initialize_ascii_map(rows);
    set_ascii_cell(rows, 0, 0, 'H');
    set_ascii_cell(rows, DIMENSIONS - 1, 0, '2');

    watchdog_start();
    run_marker_mission(rows);
    watchdog_stop();
}

static void test_obstacle_wall_avoided(void) {
    char rows[DIMENSIONS][DIMENSIONS + 1];
    initialize_ascii_map(rows);
    set_ascii_cell(rows, DIMENSIONS / 2, DIMENSIONS / 2, 'H');
    set_ascii_cell(rows, DIMENSIONS / 2 + 2, DIMENSIONS / 2, '1');
    for (int y = 0; y < DIMENSIONS; y++) {
        if (y != DIMENSIONS / 2) {
            set_ascii_cell(rows, DIMENSIONS / 2 + 1, y, '#');
        }
    }

    watchdog_start();
    run_marker_mission(rows);
    watchdog_stop();
}

static void test_low_energy_aborts_route_and_returns_home(void) {
    char rows[DIMENSIONS][DIMENSIONS + 1];
    int map[DIMENSIONS][DIMENSIONS];
    Robot robot;
    Mission mission = {.energy = 1};

    initialize_ascii_map(rows);
    set_ascii_cell(rows, DIMENSIONS / 2, DIMENSIONS / 2, 'H');
    set_ascii_cell(rows, DIMENSIONS / 2 + 1, DIMENSIONS / 2, '1');
    map_from_ascii(rows, map, &robot);

    CHECK(exploreAndReturn(&robot, map, &mission));
    CHECK(robot.xP / SQUARE_SIDE_LENGTH == DIMENSIONS / 2);
    CHECK(robot.yP / SQUARE_SIDE_LENGTH == DIMENSIONS / 2);
    CHECK(mission.delivered == 0);
    CHECK(mission.energy == 1);
}

int main(void) {
    test_smoke();
    test_heap_push_pop_and_free();
    test_grid_operations();
    test_belief_initialization();
    test_robot_movement_and_markers();
    test_dstar_queue_lazy_deletion();
    test_observe_updates_belief_and_markers();
    test_observe_respects_grid_edges();
    test_stacked_markers();
    test_visible_marker_off_frontier_path();
    test_open_map_without_markers();
    test_marker_on_edge();
    test_obstacle_wall_avoided();
    test_low_energy_aborts_route_and_returns_home();
    puts("tests passed");
    return EXIT_SUCCESS;
}
