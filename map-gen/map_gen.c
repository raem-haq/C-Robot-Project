#include "map_gen.h"
#include <assert.h>
#include <stdlib.h>

static bool in_array(int x, int arr[], int length);
static void assignNewRandomPoint(int *x, int *y, int assignedEncodings[], int assignedLength);
static void resetMap(GroundTruth map[DIMENSIONS][DIMENSIONS]);

static bool in_array(int x, int arr[], int length) {
    for (int i = 0; i < length; i++) {
        if (arr[i] == x) {
            return true;
        }
    }
    return false;
}
static void assignNewRandomPoint(int *x, int *y, int assignedEncodings[], int assignedLength) {
    int encoding;
    do {
        *x = rand() % DIMENSIONS;
        *y = rand() % DIMENSIONS;
        encoding = (*x * DIMENSIONS + *y);
    } while (in_array(encoding, assignedEncodings, assignedLength));
    assignedEncodings[assignedLength] = encoding;
}

static void resetMap(GroundTruth map[DIMENSIONS][DIMENSIONS]) {
    for (int i = 0; i < DIMENSIONS; i++) {
        for (int j = 0; j < DIMENSIONS; j++) {
            map[i][j] = GROUND_FREE;
        }
    }
}

bool createRandomMap(GroundTruth map[DIMENSIONS][DIMENSIONS], int noOfBlocked, int noOfMakers,
                     int seed, Point home) {
    assert(noOfBlocked >= 0);
    assert(noOfMakers > 0);
    assert(noOfBlocked + noOfMakers <
           DIMENSIONS * DIMENSIONS - 1); // one space reserved for home square
    int max_tries = 100;
    srand(seed);

    do {
        resetMap(map);
        int assignedSquareEncodings[noOfBlocked + noOfMakers + 1];
        assignedSquareEncodings[0] = home.x * DIMENSIONS + home.y;
        int assignedLength = 1;

        for (int i = 0; i < noOfBlocked; i++) {
            int x, y;
            assignNewRandomPoint(&x, &y, assignedSquareEncodings, assignedLength++);
            map[x][y] = GROUND_BLOCKED;
        }

        for (int i = noOfBlocked; i < noOfBlocked + noOfMakers; i++) {
            int x, y;
            assignNewRandomPoint(&x, &y, assignedSquareEncodings, assignedLength++);
            map[x][y] = GROUND_MARKED;
        }
    } while (!allMarkersReachable(map, home, noOfMakers) && --max_tries > 0);
    return max_tries > 0;
}

static const int directionX[] = {0, 1, 0, -1};
static const int directionY[] = {-1, 0, 1, 0};

bool inBounds(Point p) {
    return p.x >= 0 && p.x < DIMENSIONS && p.y >= 0 && p.y < DIMENSIONS;
}

bool allMarkersReachable(GroundTruth map[DIMENSIONS][DIMENSIONS], Point home, int noOfMarkers) {
    assert(inBounds(home));
    assert(map[home.x][home.y] != GROUND_BLOCKED);
    if (DIMENSIONS == 1)
        return noOfMarkers == 0; // marker cannot be placed on the home square

    const int DIM2 = DIMENSIONS * DIMENSIONS;
    Point queue[DIM2];
    bool visited[DIMENSIONS][DIMENSIONS];
    int reachedMarkers = 0;

    for (int i = 0; i < DIMENSIONS; i++) {
        for (int j = 0; j < DIMENSIONS; j++) {
            visited[i][j] = false;
        }
    }

    int head = 0;
    int tail = 0;
    queue[0] = home;
    tail++;
    visited[home.x][home.y] = true;

    while (tail != head) {
        Point node = queue[head];
        head = (head + 1) % DIM2;

        for (int i = 0; i < 4; i++) {
            Point nbr = {node.x + directionX[i], node.y + directionY[i]};
            if (inBounds(nbr) && !visited[nbr.x][nbr.y] && map[nbr.x][nbr.y] != GROUND_BLOCKED) {
                visited[nbr.x][nbr.y] = true;
                if (map[nbr.x][nbr.y] == GROUND_MARKED)
                    reachedMarkers++; // won't double count because we mark visited squares
                queue[tail] = nbr;
                tail = (tail + 1) % DIM2;
            }
        }
        if (reachedMarkers == noOfMarkers)
            return true;
    }
    return false;
}