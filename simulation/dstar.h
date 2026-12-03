#ifndef DSTAR_H
#define DSTAR_H

#include <stdbool.h>

#include "../constants.h"
#include "../heap.h"
#include "belief.h"

typedef struct {
    int k1;
    int k2;
} Key;

typedef struct {
    Point point;
    Key key;
} QueueEntry;

typedef struct {
    int g[DIMENSIONS][DIMENSIONS];
    int rhs[DIMENSIONS][DIMENSIONS];
    bool inQueue[DIMENSIONS][DIMENSIONS];
    Key queuedKey[DIMENSIONS][DIMENSIONS];
    MinHeap queue;
    Point start;
    Point last;
    Point home;
    int km;
    unsigned long expansions;
    Belief *map;
} DStar;

void dstarInit(DStar *ds, Belief *robotBelief, Point home);
void dstarSetRobotStart(DStar *ds, Point start);
void dstarCellChanged(DStar *ds, Point changed);
void dstarComputeShortestPath(DStar *ds);
int keyCompare(Key a, Key b);
void queueInsert(DStar *ds, Point p, Key key);
void queueRemove(DStar *ds, Point p);
Point queueTopPoint(DStar *ds);
Point queuePop(DStar *ds);
Key queueTopKey(DStar *ds);
void dstarFree(DStar *ds);

#endif
