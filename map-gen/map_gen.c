#include "map_gen.h"
#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>

static bool in_array(int x, int arr[], int length) {
    for (int i = 0; i < length; i++) {
        if (arr[i] == x) {
            return true;
        }
    }
    return false;
}

void createRandomMap(int map[DIMENSIONS][DIMENSIONS], int noOfBlocked, int noOfMakers, int seed,
                     Point home) {
    assert(noOfBlocked >= 0);
    assert(noOfMakers > 0);
    assert(noOfBlocked + noOfMakers <
           DIMENSIONS * DIMENSIONS - 1); // one space reserved for home square

    srand(seed);

    int assignedSquareEncodings[noOfBlocked + noOfMakers];

    for (int i = 0; i < noOfBlocked + noOfMakers; i++) {
        assignedSquareEncodings[i] = home.x * DIMENSIONS + home.y;
    }

    for (int i = 0; i < noOfBlocked; i++) {
        int x, y, encoding;
        do {
            x = rand() % DIMENSIONS;
            y = rand() % DIMENSIONS;
            encoding = (x * DIMENSIONS + y);
        } while (in_array(encoding, assignedSquareEncodings, i));
        assignedSquareEncodings[i] = encoding;
        map[x][y] = 0;
    }

    for (int i = noOfBlocked; i < noOfBlocked + noOfMakers; i++) {
        int x, y, encoding;
        do {
            x = rand() % DIMENSIONS;
            y = rand() % DIMENSIONS;
            encoding = (x * DIMENSIONS + y);
        } while (in_array(encoding, assignedSquareEncodings, i));
        assignedSquareEncodings[i] = encoding;
        map[x][y] = 3; // just one marker for now
    }
}