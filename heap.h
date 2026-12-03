#ifndef MINHEAP_H
#define MINHEAP_H

#include <stddef.h>

typedef int (*CompareFn)(const void *a, const void *b);

typedef struct {
    void *data;
    int size;
    int capacity;
    size_t elementSize;
    CompareFn compare;
} MinHeap;

void heapInit(MinHeap *heap, int capacity, size_t elementSize, CompareFn compare);
void heapPush(MinHeap *heap, const void *element);
void heapPop(MinHeap *heap, void *result);
const void *heapPeek(const MinHeap *heap);
int heapEmpty(const MinHeap *heap);
void heapFree(MinHeap *heap);

#endif