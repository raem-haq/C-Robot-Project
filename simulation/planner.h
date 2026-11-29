#ifndef PLANNER_H
#define PLANNER_H

#include <stdbool.h>

#include "belief.h"
#include "mission.h"
#include "robot.h"

enum { OBSERVATION_MAX_CHANGED_CELLS = 6 };

bool exploreAndReturn(Robot *robotPtr, int map[DIMENSIONS][DIMENSIONS], Mission *mission);
void observe(Robot *robotPtr, int groundTruthMap[DIMENSIONS][DIMENSIONS], Belief *belief,
             Point changedCells[OBSERVATION_MAX_CHANGED_CELLS], int *changedCount);

#endif
