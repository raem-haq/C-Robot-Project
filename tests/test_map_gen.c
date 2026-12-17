#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "../constants.h"
#include "../map-gen/map_gen.h"

#ifndef TEST_TIMEOUT
#define TEST_TIMEOUT 30
#endif

#define CHECK(condition)                                                                           \
    do {                                                                                           \
        if (!(condition)) {                                                                        \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #condition);          \
            exit(EXIT_FAILURE);                                                                    \
        }                                                                                           \
    } while (0)

static void resetMap(GroundTruth map[DIMENSIONS][DIMENSIONS]) {
    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            map[x][y] = GROUND_FREE;
        }
    }
}

static int countMapCells(GroundTruth map[DIMENSIONS][DIMENSIONS], GroundTruth value) {
    int count = 0;
    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            if (map[x][y] == value) {
                count++;
            }
        }
    }
    return count;
}

static void testAllMarkersReachableOpenMap(void) {
    GroundTruth map[DIMENSIONS][DIMENSIONS];

    resetMap(map);
    map[2][3] = GROUND_MARKED;
    map[7][6] = GROUND_MARKED;

    CHECK(allMarkersReachable(map, (Point){5, 5}, 2));
}

static void testAllMarkersReachableDisconnectedMarkers(void) {
    GroundTruth map[DIMENSIONS][DIMENSIONS];

    resetMap(map);
    map[1][1] = GROUND_MARKED;
    map[8][8] = GROUND_MARKED;
    map[1][2] = GROUND_BLOCKED;
    map[2][1] = GROUND_BLOCKED;
    map[0][1] = GROUND_BLOCKED;
    map[1][0] = GROUND_BLOCKED;

    CHECK(!allMarkersReachable(map, (Point){5, 5}, 2));
}

static void testAllMarkersReachableGridEdges(void) {
    GroundTruth map[DIMENSIONS][DIMENSIONS];

    resetMap(map);
    map[DIMENSIONS - 1][DIMENSIONS - 1] = GROUND_MARKED;

    CHECK(allMarkersReachable(map, (Point){0, 0}, 1));
}

static void testAllMarkersReachableWithZeroMarkers(void) {
    GroundTruth map[DIMENSIONS][DIMENSIONS];

    resetMap(map);

    CHECK(allMarkersReachable(map, (Point){3, 4}, 0));
}

static void testCreateRandomMapContents(void) {
    GroundTruth map[DIMENSIONS][DIMENSIONS];
    const Point home = {4, 4};
    const int blocked = 15;
    const int markers = 8;

    alarm(TEST_TIMEOUT);
    CHECK(createRandomMap(map, blocked, markers, 12345, home));
    alarm(0);

    CHECK(map[home.x][home.y] == GROUND_FREE);
    CHECK(countMapCells(map, GROUND_BLOCKED) == blocked);
    CHECK(countMapCells(map, GROUND_MARKED) == markers);
    CHECK(allMarkersReachable(map, home, markers));
}

static void testCreateRandomMapIsSeeded(void) {
    GroundTruth first[DIMENSIONS][DIMENSIONS];
    GroundTruth second[DIMENSIONS][DIMENSIONS];
    const Point home = {4, 4};

    alarm(TEST_TIMEOUT);
    CHECK(createRandomMap(first, 15, 8, 9876, home));
    CHECK(createRandomMap(second, 15, 8, 9876, home));
    alarm(0);

    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            CHECK(first[x][y] == second[x][y]);
        }
    }
}

int main(void) {
    printf("Testing if all markers are reachable...\n");
    testAllMarkersReachableOpenMap();
    printf("Testing if all markers are reachable with disconnected markers...\n");
    testAllMarkersReachableDisconnectedMarkers();
    printf("Testing if all markers are reachable with markers on grid edges...\n");
    testAllMarkersReachableGridEdges();
    printf("Testing if all markers are reachable with zero markers...\n");
    testAllMarkersReachableWithZeroMarkers();
    printf("Testing if createRandomMap generates correct contents...\n");
    testCreateRandomMapContents();
    printf("Testing if createRandomMap is seeded...\n");
    testCreateRandomMapIsSeeded();
    puts("All map-gen tests passed");
    return EXIT_SUCCESS;
}
