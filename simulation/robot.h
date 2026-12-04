#ifndef ROBOT_H
#define ROBOT_H

#include <stdbool.h>

#include "../constants.h"

typedef int Pixel;

typedef enum { DIRECTION_NORTH, DIRECTION_EAST, DIRECTION_SOUTH, DIRECTION_WEST } Direction;

typedef struct {
    Pixel xP;
    Pixel yP;
    Direction direction;
    bool isCarryingMarker;
} Robot;

void drawRobot(Robot *);

int canForward(Robot *, GroundTruth[DIMENSIONS][DIMENSIONS]);
void left(Robot *, GroundTruth[DIMENSIONS][DIMENSIONS]);
void right(Robot *, GroundTruth[DIMENSIONS][DIMENSIONS]);
void forward(Robot *, GroundTruth[DIMENSIONS][DIMENSIONS]);
void goHome(Robot *, char *, int, GroundTruth[DIMENSIONS][DIMENSIONS]);
void turnAround(Robot *, GroundTruth[DIMENSIONS][DIMENSIONS]);

int atMarker(Robot *, GroundTruth[DIMENSIONS][DIMENSIONS]);
void initRobot(Robot *, Pixel, Pixel, Direction);
void drawForeground(Robot *, GroundTruth[DIMENSIONS][DIMENSIONS]);

#endif