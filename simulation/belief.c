#include "belief.h"

void beliefInit(Belief *belief) {
    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            belief->cell[x][y] = UNKNOWN;
            belief->markers[x][y] = 0;
        }
    }
}
