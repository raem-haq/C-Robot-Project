#ifndef GRID_H
#define GRID_H

#include "../constants.h"

void displayBlocksAndGoals(GroundTruth[DIMENSIONS][DIMENSIONS]);
void drawGrid(void);
void initGrid(GroundTruth[DIMENSIONS][DIMENSIONS]);
void addObstacle(GroundTruth[DIMENSIONS][DIMENSIONS], int, int);
void addMarker(GroundTruth[DIMENSIONS][DIMENSIONS], int, int);
void addHome(GroundTruth[DIMENSIONS][DIMENSIONS], int, int);

#endif
