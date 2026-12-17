#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "../constants.h"
#include "../heap.h"
#include "../map-gen/map_gen.h"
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

static void watchdogStart(void) {
    alarm(TEST_TIMEOUT);
}

static void watchdogStop(void) {
    alarm(0);
}

static void mapFromAscii(const char rows[DIMENSIONS][DIMENSIONS + 1],
                         GroundTruth map[DIMENSIONS][DIMENSIONS], Robot *robot) {
    int homeX = -1;
    int homeY = -1;

    for (int y = 0; y < DIMENSIONS; y++) {
        for (int x = 0; x < DIMENSIONS; x++) {
            char cell = rows[y][x];
            if (cell == '#') {
                map[x][y] = GROUND_BLOCKED;
            } else if (cell == '.') {
                map[x][y] = GROUND_FREE;
            } else if (cell == 'H') {
                CHECK(homeX < 0);
                homeX = x;
                homeY = y;
                map[x][y] = GROUND_FREE;
            } else if (cell >= '1' && cell <= '9') {
                map[x][y] = GROUND_MARKED;
            } else {
                CHECK(0 && "invalid ASCII map character");
            }
        }
    }

    CHECK(homeX >= 0);
    initRobot(robot, homeX * SQUARE_SIDE_LENGTH, homeY * SQUARE_SIDE_LENGTH, DIRECTION_EAST);
}

static void setAsciiCell(char rows[DIMENSIONS][DIMENSIONS + 1], int x, int y, char value) {
    rows[y][x] = value;
}

static int countGroundTruthMarkers(GroundTruth map[DIMENSIONS][DIMENSIONS]) {
    int total = 0;
    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            if (map[x][y] == GROUND_MARKED) {
                total++;
            }
        }
    }
    return total;
}

static void runMarkerMission(char rows[DIMENSIONS][DIMENSIONS + 1]) {
    GroundTruth map[DIMENSIONS][DIMENSIONS];
    Robot robot;
    Mission mission = {.energy = ENERGY_DEFAULT};

    mapFromAscii(rows, map, &robot);
    int initialMarkerTotal = countGroundTruthMarkers(map);
    CHECK(exploreAndReturn(&robot, map, &mission));
    CHECK(countGroundTruthMarkers(map) == 0);
    CHECK(mission.delivered == initialMarkerTotal);
    CHECK(mission.energy == ENERGY_DEFAULT - mission.steps);
}

static void initializeAsciiMap(char rows[DIMENSIONS][DIMENSIONS + 1]) {
    for (int y = 0; y < DIMENSIONS; y++) {
        for (int x = 0; x < DIMENSIONS; x++) {
            rows[y][x] = '.';
        }
        rows[y][DIMENSIONS] = '\0';
    }
}

static void testSmoke(void) {
    watchdogStart();
    CHECK(1 == 1);
    watchdogStop();
}

static int compareInts(const void *left, const void *right) {
    int a = *(const int *)left;
    int b = *(const int *)right;
    return (a > b) - (a < b);
}

static void testHeapPushPopAndFree(void) {
    MinHeap heap;
    heapInit(&heap, 2, sizeof(int), compareInts);
    CHECK(heapEmpty(&heap));

    int values[] = {42, 7, 19};
    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); i++) {
        heapPush(&heap, &values[i]);
    }

    CHECK(*(const int *)heapPeek(&heap) == 7);
    int popped;
    heapPop(&heap, &popped);
    CHECK(popped == 7);
    heapPop(&heap, &popped);
    CHECK(popped == 19);
    heapPop(&heap, &popped);
    CHECK(popped == 42);
    CHECK(heapEmpty(&heap));
    heapFree(&heap);
}

static void testGridOperations(void) {
    GroundTruth map[DIMENSIONS][DIMENSIONS];
    initGrid(map);

    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            CHECK(map[x][y] == GROUND_FREE);
        }
    }

    addObstacle(map, 1, 2);
    addMarker(map, 3, 4);
    addMarker(map, 3, 4);
    addHome(map, 5, 6);
    CHECK(map[1][2] == GROUND_BLOCKED);
    CHECK(map[3][4] == GROUND_MARKED);
    CHECK(map[5][6] == GROUND_FREE);
}

static void testBeliefInitialization(void) {
    Belief belief;
    beliefInit(&belief);

    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            CHECK(belief.cell[x][y] == UNKNOWN);
            CHECK(belief.markers[x][y] == 0);
        }
    }
}

static void testRobotMovementAndMarkers(void) {
    GroundTruth map[DIMENSIONS][DIMENSIONS];
    Robot robot;
    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            map[x][y] = GROUND_FREE;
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

    map[2][4] = GROUND_BLOCKED;
    CHECK(!canForward(&robot, map));
    map[2][4] = GROUND_MARKED;
    CHECK(canForward(&robot, map));
    forward(&robot, map);
    CHECK(atMarker(&robot, map));

    left(&robot, map);
    CHECK(robot.direction == DIRECTION_EAST);
}

static void testDstarQueueLazyDeletion(void) {
    DStar ds;
    Belief belief;
    Point first = {1, 2};
    Point second = {3, 4};
    Key infinite = {INT_MAX, INT_MAX};

    beliefInit(&belief);
    dstarInit(&ds, &belief, (Point){0, 0});
    CHECK(keyCompare((Key){1, 2}, (Key){1, 3}) < 0);
    CHECK(keyCompare((Key){2, 0}, (Key){1, INT_MAX}) > 0);
    CHECK(keyCompare(queueTopKey(&ds), (Key){0, 0}) == 0);
    Point initial = queuePop(&ds);
    CHECK(initial.x == 0 && initial.y == 0);
    CHECK(keyCompare(queueTopKey(&ds), infinite) == 0);

    queueInsert(&ds, first, (Key){5, 0});
    queueInsert(&ds, second, (Key){3, 1});
    queueInsert(&ds, first, (Key){1, 4});
    queueRemove(&ds, second);

    CHECK(keyCompare(queueTopKey(&ds), (Key){1, 4}) == 0);
    Point top = queueTopPoint(&ds);
    CHECK(top.x == first.x && top.y == first.y);
    Point popped = queuePop(&ds);
    CHECK(popped.x == first.x && popped.y == first.y);
    CHECK(keyCompare(queueTopKey(&ds), infinite) == 0);
    dstarFree(&ds);
}

static void testObserveUpdatesBeliefAndMarkers(void) {
    GroundTruth map[DIMENSIONS][DIMENSIONS];
    Belief belief;
    Robot robot;
    const int x = DIMENSIONS / 2;
    const int y = DIMENSIONS / 2;

    for (int mapX = 0; mapX < DIMENSIONS; mapX++) {
        for (int mapY = 0; mapY < DIMENSIONS; mapY++) {
            map[mapX][mapY] = GROUND_FREE;
        }
    }

    map[x][y] = GROUND_FREE;
    map[x + 1][y] = GROUND_MARKED;
    map[x][y - 1] = GROUND_MARKED;
    map[x][y + 1] = GROUND_FREE;
    map[x + 1][y - 1] = GROUND_BLOCKED;
    map[x + 1][y + 1] = GROUND_MARKED;

    beliefInit(&belief);
    initRobot(&robot, x * SQUARE_SIDE_LENGTH, y * SQUARE_SIDE_LENGTH, DIRECTION_EAST);
    Point changedCells[OBSERVATION_MAX_CHANGED_CELLS];
    int changedCount;
    observe(&robot, map, &belief, changedCells, &changedCount);
    CHECK(changedCount == 6);
    CHECK(changedCells[0].x == x && changedCells[0].y == y);
    CHECK(changedCells[1].x == x + 1 && changedCells[1].y == y);
    CHECK(changedCells[2].x == x && changedCells[2].y == y - 1);
    CHECK(changedCells[3].x == x && changedCells[3].y == y + 1);
    CHECK(changedCells[4].x == x + 1 && changedCells[4].y == y - 1);
    CHECK(changedCells[5].x == x + 1 && changedCells[5].y == y + 1);
    observe(&robot, map, &belief, changedCells, &changedCount);
    CHECK(changedCount == 0);

    for (int mapX = 0; mapX < DIMENSIONS; mapX++) {
        for (int mapY = 0; mapY < DIMENSIONS; mapY++) {
            if (belief.cell[mapX][mapY] == BLOCKED) {
                CHECK(map[mapX][mapY] == GROUND_BLOCKED);
            }
            if (belief.cell[mapX][mapY] == FREE) {
                CHECK(map[mapX][mapY] != GROUND_BLOCKED);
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
    CHECK(belief.markers[x + 1][y] == 1);
    CHECK(belief.markers[x][y - 1] == 1);
    CHECK(belief.markers[x][y + 1] == 0);
    CHECK(belief.markers[x + 1][y - 1] == 0);
    CHECK(belief.markers[x + 1][y + 1] == 1);
    CHECK(belief.markers[x - 1][y] == 0);
}

static void testMarkerMission(void) {
    char rows[DIMENSIONS][DIMENSIONS + 1];
    initializeAsciiMap(rows);
    setAsciiCell(rows, DIMENSIONS / 2, DIMENSIONS / 2, 'H');
    setAsciiCell(rows, DIMENSIONS / 2 + 1, DIMENSIONS / 2, '3');

    watchdogStart();
    runMarkerMission(rows);
    watchdogStop();
}

static void testVisibleMarkerOffFrontierPath(void) {
    char rows[DIMENSIONS][DIMENSIONS + 1];
    initializeAsciiMap(rows);
    setAsciiCell(rows, DIMENSIONS / 2, DIMENSIONS / 2, 'H');
    setAsciiCell(rows, DIMENSIONS / 2, DIMENSIONS / 2 - 1, '1');

    watchdogStart();
    runMarkerMission(rows);
    watchdogStop();
}

static void testObserveRespectsGridEdges(void) {
    GroundTruth map[DIMENSIONS][DIMENSIONS];
    Belief belief;
    Robot robot;

    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            map[x][y] = GROUND_FREE;
        }
    }
    map[1][0] = GROUND_BLOCKED;
    map[0][1] = GROUND_MARKED;

    beliefInit(&belief);
    initRobot(&robot, 0, 0, DIRECTION_EAST);
    Point changedCells[OBSERVATION_MAX_CHANGED_CELLS];
    int changedCount;
    observe(&robot, map, &belief, changedCells, &changedCount);
    CHECK(changedCount == 4);
    CHECK(changedCells[3].x == 1 && changedCells[3].y == 1);

    CHECK(belief.cell[0][0] == FREE);
    CHECK(belief.cell[1][0] == BLOCKED);
    CHECK(belief.cell[0][1] == FREE);
    CHECK(belief.markers[0][1] == 1);
    CHECK(belief.cell[DIMENSIONS - 1][DIMENSIONS - 1] == UNKNOWN);
}

static void testOpenMapWithoutMarkers(void) {
    char rows[DIMENSIONS][DIMENSIONS + 1];
    initializeAsciiMap(rows);
    setAsciiCell(rows, 0, 0, 'H');

    watchdogStart();
    runMarkerMission(rows);
    watchdogStop();
}

static void testMarkerOnEdge(void) {
    char rows[DIMENSIONS][DIMENSIONS + 1];
    initializeAsciiMap(rows);
    setAsciiCell(rows, 0, 0, 'H');
    setAsciiCell(rows, DIMENSIONS - 1, 0, '2');

    watchdogStart();
    runMarkerMission(rows);
    watchdogStop();
}

static void testObstacleWallAvoided(void) {
    char rows[DIMENSIONS][DIMENSIONS + 1];
    initializeAsciiMap(rows);
    setAsciiCell(rows, DIMENSIONS / 2, DIMENSIONS / 2, 'H');
    setAsciiCell(rows, DIMENSIONS / 2 + 2, DIMENSIONS / 2, '1');
    for (int y = 0; y < DIMENSIONS; y++) {
        if (y != DIMENSIONS / 2) {
            setAsciiCell(rows, DIMENSIONS / 2 + 1, y, '#');
        }
    }

    watchdogStart();
    runMarkerMission(rows);
    watchdogStop();
}

static void testLowEnergyAbortsRouteAndReturnsHome(void) {
    char rows[DIMENSIONS][DIMENSIONS + 1];
    GroundTruth map[DIMENSIONS][DIMENSIONS];
    Robot robot;
    Mission mission = {.energy = 1};

    initializeAsciiMap(rows);
    setAsciiCell(rows, DIMENSIONS / 2, DIMENSIONS / 2, 'H');
    setAsciiCell(rows, DIMENSIONS / 2 + 1, DIMENSIONS / 2, '1');
    mapFromAscii(rows, map, &robot);

    CHECK(exploreAndReturn(&robot, map, &mission));
    CHECK(robot.xP / SQUARE_SIDE_LENGTH == DIMENSIONS / 2);
    CHECK(robot.yP / SQUARE_SIDE_LENGTH == DIMENSIONS / 2);
    CHECK(mission.delivered == 0);
    CHECK(mission.energy == 1);
}

static void testGeneratedMapsExerciseOtherModules(void) {
    const int seeds[] = {12345, 4242, 98765};
    const Point home = {DIMENSIONS / 2, DIMENSIONS / 2};

    for (size_t seedIndex = 0;
         seedIndex < sizeof(seeds) / sizeof(seeds[0]); seedIndex++) {
        GroundTruth map[DIMENSIONS][DIMENSIONS];
        GroundTruth missionMap[DIMENSIONS][DIMENSIONS];
        Belief belief;
        DStar dstar;
        Robot robot;
        Mission mission = {.energy = ENERGY_DEFAULT};

        watchdogStart();
        CHECK(createRandomMap(map, 15, 8, seeds[seedIndex], home));
        watchdogStop();

        CHECK(map[home.x][home.y] == GROUND_FREE);
        CHECK(countGroundTruthMarkers(map) == 8);

        beliefInit(&belief);
        initRobot(&robot, home.x * SQUARE_SIDE_LENGTH, home.y * SQUARE_SIDE_LENGTH,
                  DIRECTION_EAST);

        Point changedCells[OBSERVATION_MAX_CHANGED_CELLS];
        int changedCount;
        observe(&robot, map, &belief, changedCells, &changedCount);
        CHECK(changedCount >= 0 && changedCount <= OBSERVATION_MAX_CHANGED_CELLS);
        for (int i = 0; i < changedCount; i++) {
            Point changed = changedCells[i];
            Knowledge knowledge =
                map[changed.x][changed.y] == GROUND_BLOCKED ? BLOCKED : FREE;
            CHECK(belief.cell[changed.x][changed.y] == knowledge);
        }

        for (int x = 0; x < DIMENSIONS; x++) {
            for (int y = 0; y < DIMENSIONS; y++) {
                belief.cell[x][y] =
                    map[x][y] == GROUND_BLOCKED ? BLOCKED : FREE;
            }
        }
        dstarInit(&dstar, &belief, home);
        dstarSetRobotStart(&dstar, home);
        dstarComputeShortestPath(&dstar);
        CHECK(dstar.map == &belief);
        dstarFree(&dstar);

        for (int x = 0; x < DIMENSIONS; x++) {
            for (int y = 0; y < DIMENSIONS; y++) {
                missionMap[x][y] = map[x][y];
            }
        }
        initRobot(&robot, home.x * SQUARE_SIDE_LENGTH, home.y * SQUARE_SIDE_LENGTH,
                  DIRECTION_EAST);

        watchdogStart();
        CHECK(exploreAndReturn(&robot, missionMap, &mission));
        watchdogStop();
        CHECK(countGroundTruthMarkers(missionMap) == 0);
        CHECK(mission.delivered == 8);
        CHECK(mission.energy == ENERGY_DEFAULT - mission.steps);
    }
}

int main(void) {
    testSmoke();
    testHeapPushPopAndFree();
    testGridOperations();
    testBeliefInitialization();
    testRobotMovementAndMarkers();
    testDstarQueueLazyDeletion();
    testObserveUpdatesBeliefAndMarkers();
    testObserveRespectsGridEdges();
    testMarkerMission();
    testVisibleMarkerOffFrontierPath();
    testOpenMapWithoutMarkers();
    testMarkerOnEdge();
    testObstacleWallAvoided();
    testLowEnergyAbortsRouteAndReturnsHome();
    testGeneratedMapsExerciseOtherModules();
    puts("tests passed");
    return EXIT_SUCCESS;
}
