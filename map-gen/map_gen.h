#ifndef MAP_GEN
#define MAP_GEN

#include "../constants.h"
#include "../simulation/belief.h"

void createRandomMap(int map[DIMENSIONS][DIMENSIONS], int noOfBlocked, int noOfMakers, int seed,
                     Point home);

#endif