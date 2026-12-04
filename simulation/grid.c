#include "../constants.h"
#include "../drawing/graphics.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void displayBlocksAndGoals(GroundTruth[DIMENSIONS][DIMENSIONS]);
void drawGrid(void);

void initGrid(GroundTruth[DIMENSIONS][DIMENSIONS]);

void addObstacle(GroundTruth[DIMENSIONS][DIMENSIONS], int, int);
void addMarker(GroundTruth[DIMENSIONS][DIMENSIONS], int, int);
void addHome(GroundTruth[DIMENSIONS][DIMENSIONS], int, int);

void initGrid(GroundTruth map[DIMENSIONS][DIMENSIONS]) {
    for (int i = 0; i < DIMENSIONS; i++) {
        for (int j = 0; j < DIMENSIONS; j++) {
            map[i][j] = GROUND_FREE;
        }
    }
}

void displayBlocksAndGoals(GroundTruth map[DIMENSIONS][DIMENSIONS]) {
    for (int i = 0; i < DIMENSIONS; i++) {
        for (int j = 0; j < DIMENSIONS; j++) {
            if (map[i][j] == GROUND_BLOCKED) {
                setColour(black);
                fillRect(SQUARE_SIDE_LENGTH * i, SQUARE_SIDE_LENGTH * j, SQUARE_SIDE_LENGTH,
                         SQUARE_SIDE_LENGTH);
            } else if (map[i][j] == GROUND_MARKED) {
                setColour(lightgray);
                fillRect(SQUARE_SIDE_LENGTH * i, SQUARE_SIDE_LENGTH * j, SQUARE_SIDE_LENGTH,
                         SQUARE_SIDE_LENGTH);
            }
        }
    }
}

void drawGrid() {
    background();
    setColour(black);
    for (int i = 0; i < DIMENSIONS; i++) {
        for (int j = 0; j < DIMENSIONS; j++) {
            drawRect(SQUARE_SIDE_LENGTH * i, SQUARE_SIDE_LENGTH * j, SQUARE_SIDE_LENGTH,
                     SQUARE_SIDE_LENGTH);
        }
    }
    foreground();
}

void addMarker(GroundTruth map[DIMENSIONS][DIMENSIONS], int x, int y) {
    assert(map != NULL);
    assert(x >= 0 && x < DIMENSIONS);
    assert(y >= 0 && y < DIMENSIONS);
    switch (map[x][y]) {
    case GROUND_BLOCKED:
        printf("ERROR: CANNOT PLACE MARKER ON OBSTACLE\n");
        break;
    case GROUND_FREE:
        map[x][y] = GROUND_MARKED;
        break;
    case GROUND_MARKED:
        break;
    }
}

void addObstacle(GroundTruth map[DIMENSIONS][DIMENSIONS], int x, int y) {
    assert(map != NULL);
    assert(x >= 0 && x < DIMENSIONS);
    assert(y >= 0 && y < DIMENSIONS);
    switch (map[x][y]) {
    case GROUND_FREE:
        map[x][y] = GROUND_BLOCKED;
        break;
    case GROUND_BLOCKED:
        break;
    case GROUND_MARKED:
        printf("ERROR: CANNOT PLACE OBSTACLE ON MARKER\n");
        break;
    }
}

void addHome(GroundTruth map[DIMENSIONS][DIMENSIONS], int x, int y) {
    assert(map != NULL);
    assert(x >= 0 && x < DIMENSIONS);
    assert(y >= 0 && y < DIMENSIONS);
    map[x][y] = GROUND_FREE;
}