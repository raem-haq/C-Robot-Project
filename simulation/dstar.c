#include "dstar.h"
#include <assert.h>
#include <limits.h>
#include <stdlib.h>

static bool entryIsCurrent(const DStar *ds, const QueueEntry *entry);
static void discardStaleEntries(DStar *ds);
static int compareQueueEntries(const void *left, const void *right);
static int heuristic(Point a, Point b);
static bool inBounds(Point p);
static bool isSamePoint(Point a, Point b);
static int min(int a, int b);
static int safeAdd(int a, int b);
static int edgeCost(const DStar *ds, Point from, Point to);
// static int scanChangedCells(Point changed[DIMENSIONS * DIMENSIONS]);
static void updateVertex(DStar *ds, Point p);
static Key calculateKey(DStar *ds, Point p);
static const int directionX[] = {0, 1, 0, -1};
static const int directionY[] = {-1, 0, 1, 0};

static int compareQueueEntries(const void *left, const void *right) {
    const QueueEntry *leftEntry = left;
    const QueueEntry *rightEntry = right;
    return keyCompare(leftEntry->key, rightEntry->key);
}

void dstarInit(DStar *ds, Belief *robotBelief, Point home) {
    assert(ds != NULL);

    for (int x = 0; x < DIMENSIONS; x++) {
        for (int y = 0; y < DIMENSIONS; y++) {
            ds->g[x][y] = INT_MAX;
            ds->rhs[x][y] = INT_MAX;
            ds->inQueue[x][y] = false;
            ds->queuedKey[x][y] = (Key){INT_MAX, INT_MAX};
        }
    }

    ds->start = ds->last = ds->home = home;
    ds->rhs[home.x][home.y] = 0;
    ds->km = 0;
    ds->expansions = 0;
    ds->map = robotBelief;
    heapInit(&ds->queue, DIMENSIONS * DIMENSIONS, sizeof(QueueEntry), compareQueueEntries);
    queueInsert(ds, home, calculateKey(ds, home));
}

int keyCompare(Key a, Key b) {
    if (a.k1 < b.k1) {
        return -1;
    }
    if (a.k1 > b.k1) {
        return 1;
    }
    if (a.k2 < b.k2) {
        return -1;
    }
    if (a.k2 > b.k2) {
        return 1;
    }
    return 0;
}

void dstarFree(DStar *ds) {
    assert(ds != NULL);
    heapFree(&ds->queue);
}

static int min(int a, int b) {
    return a < b ? a : b;
}

static int safeAdd(int a, int b) {
    if (a == INT_MAX || b == INT_MAX) {
        return INT_MAX;
    }
    return a > INT_MAX - b ? INT_MAX : a + b;
}

void queueInsert(DStar *ds, Point p, Key key) {
    assert(ds != NULL);

    ds->inQueue[p.x][p.y] = true;
    ds->queuedKey[p.x][p.y] = key;
    QueueEntry entry = {p, key};
    heapPush(&ds->queue, &entry);
}

void queueRemove(DStar *ds, Point p) {
    assert(ds != NULL);

    ds->inQueue[p.x][p.y] = false;
}

static void discardStaleEntries(DStar *ds) {
    while (!heapEmpty(&ds->queue)) {
        const QueueEntry *entry = heapPeek(&ds->queue);
        if (entryIsCurrent(ds, entry)) {
            return;
        }
        heapPop(&ds->queue, NULL);
    }
}

static bool entryIsCurrent(const DStar *ds, const QueueEntry *entry) {
    Point p = entry->point;
    return ds->inQueue[p.x][p.y] && keyCompare(entry->key, ds->queuedKey[p.x][p.y]) == 0;
}

Point queueTopPoint(DStar *ds) {
    assert(ds != NULL);
    discardStaleEntries(ds);
    assert(!heapEmpty(&ds->queue));

    const QueueEntry *entry = heapPeek(&ds->queue);
    return entry->point;
}

Point queuePop(DStar *ds) {
    assert(ds != NULL);
    discardStaleEntries(ds);
    assert(!heapEmpty(&ds->queue));

    QueueEntry entry;
    heapPop(&ds->queue, &entry);
    ds->inQueue[entry.point.x][entry.point.y] = false;
    return entry.point;
}

Key queueTopKey(DStar *ds) {
    assert(ds != NULL);
    discardStaleEntries(ds);

    if (heapEmpty(&ds->queue)) {
        return (Key){INT_MAX, INT_MAX};
    }

    const QueueEntry *entry = heapPeek(&ds->queue);
    return entry->key;
}

static Key calculateKey(DStar *ds, Point p) {
    int v = min(ds->g[p.x][p.y], ds->rhs[p.x][p.y]);
    int k1 = safeAdd(v, heuristic(ds->home, p));
    return (Key){k1, v};
}

static int heuristic(Point a, Point b) {
    return abs(a.x - b.x) + abs(a.y - b.y);
}

void dstarSetRobotStart(DStar *ds, Point start) {
    assert(ds != NULL);
    assert(inBounds(start));

    ds->km += heuristic(ds->last, start);
    ds->last = start;
    ds->start = start;
}

void dstarCellChanged(DStar *ds, Point changed) {
    assert(ds != NULL);
    assert(inBounds(changed));

    updateVertex(ds, changed);
    for (int i = 0; i < 4; i++) {
        Point neighbor = {changed.x + directionX[i], changed.y + directionY[i]};
        if (inBounds(neighbor)) {
            updateVertex(ds, neighbor);
        }
    }
}

static void updateVertex(DStar *ds, Point p) {
    if (!isSamePoint(p, ds->start)) {
        int smallest = INT_MAX;
        for (int i = 0; i < 4; i++) {
            Point pred = {p.x + directionX[i], p.y + directionY[i]};
            if (!inBounds(pred))
                continue;
            smallest = min(smallest, safeAdd(ds->g[pred.x][pred.y], edgeCost(ds, p, pred)));
        }
        ds->rhs[p.x][p.y] = smallest;
    }
    queueRemove(ds, p);
    if (ds->g[p.x][p.y] != ds->rhs[p.x][p.y]) {
        queueInsert(ds, p, calculateKey(ds, p));
    }
}

static bool isSamePoint(Point a, Point b) {
    return (a.x == b.x && a.y == b.y);
}

void dstarComputeShortestPath(DStar *ds) {
    Point start = ds->start;
    while (keyCompare(queueTopKey(ds), calculateKey(ds, ds->start)) < 0 ||
           ds->rhs[start.x][start.y] > ds->g[start.x][start.y]) {
        Point u = queueTopPoint(ds);
        Key keyOld = queueTopKey(ds);
        Key keyNew = calculateKey(ds, u);
        ds->expansions++;

        if (keyCompare(keyOld, keyNew) < 0) {
            queueInsert(ds, u, keyNew);
        } else if (ds->g[u.x][u.y] > ds->rhs[u.x][u.y]) {
            ds->g[u.x][u.y] = ds->rhs[u.x][u.y];
            queueRemove(ds, u);
            for (int i = 0; i < 4; i++) {
                Point pred = {u.x + directionX[i], u.y + directionY[i]};
                if (inBounds(pred))
                    updateVertex(ds, pred);
            }
        } else {
            ds->g[u.x][u.y] = INT_MAX;
            updateVertex(ds, u);
            for (int i = 0; i < 4; i++) {
                Point pred = {u.x + directionX[i], u.y + directionY[i]};
                if (inBounds(pred))
                    updateVertex(ds, pred);
            }
        }
    }
}

static bool inBounds(Point p) {
    return (p.x >= 0 && p.x < DIMENSIONS && p.y >= 0 && p.y < DIMENSIONS);
}

/* Maybe needed for testing but definitely not for planner.c
static bool bestSuccessor(const DStar *ds, Point *out) {
    int best = INT_MAX;
    for (int i = 0; i < 4; i++) {
        Point s = {ds->start.x + directionX[i], ds->start.y + directionY[i]};
        if (!inBounds(s))
            continue;
        int c = safeAdd(ds->g[s.x][s.y], edgeCost(ds, ds->start, s));
        if (c < best) {
            best = c;
            *out = s;
        }
    }
    return best != INT_MAX; // false = no known path
}

void dstarMain(DStar *ds, Belief *b, Point home) { // returns to home square
    dstarInit(ds, b, home);
    dstarComputeShortestPath(ds);
    while (!isSamePoint(ds->start, ds->home)) {
        Point next;
        if (!bestSuccessor(ds, &next))
            break;

        ds->start = next; // robot needs to move to next

        Point changed[DIMENSIONS * DIMENSIONS];
        int n = scanChangedCells(changed);
        if (n > 0) {
            ds->km += heuristic(ds->last, ds->start);
            ds->last = ds->start;

            for (int k = 0; k < n; k++) {
                updateVertex(ds, changed[k]);
                for (int i = 0; i < 4; i++) {
                    Point p = {changed[k].x + directionX[i], changed[k].y + directionY[i]};
                    if (inBounds(p))
                        updateVertex(ds, p);
                }
            }
            dstarComputeShortestPath(ds);
        }
    }
}
static int scanChangedCells(Point changed[DIMENSIONS * DIMENSIONS]) { // Where belief changed.
    (void)changed;
    return 0;
}

*/
static bool areAdjacent(Point a, Point b) {
    return abs(a.x - b.x) + abs(a.y - b.y) == 1;
}

static int edgeCost(const DStar *ds, Point from, Point to) {
    assert(areAdjacent(from, to));
    assert(inBounds(from));
    assert(inBounds(to));
    return ds->map->cell[to.x][to.y] == FREE ? 1 : INT_MAX; // INT_MAX if UNKNOWN or BLOCKED.
}