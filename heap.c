#include "heap.h"

#include <assert.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void heapError(MinHeap *heap, const char *message) {
    heapFree(heap);
    fprintf(stderr, "ERROR: %s\n", message);
    exit(EXIT_FAILURE);
}

static void *heapElement(MinHeap *heap, int index) {
    return (char *)heap->data + (size_t)index * heap->elementSize;
}

void heapInit(MinHeap *heap, int capacity, size_t elementSize, CompareFn compare) {
    assert(heap != NULL);
    heap->data = NULL;
    heap->size = 0;
    heap->capacity = 0;
    heap->elementSize = elementSize;
    heap->compare = compare;

    if (heap->elementSize == 0 || heap->compare == NULL || capacity <= 0) {
        heapError(heap, "Heap requires an element size, comparator, and positive capacity");
    }

    if ((size_t)capacity > SIZE_MAX / heap->elementSize) {
        heapError(heap, "Heap capacity is too large");
    }

    heap->data = malloc((size_t)capacity * heap->elementSize);
    if (heap->data == NULL) {
        heapError(heap, "Could not allocate heap storage");
    }
    heap->capacity = capacity;
}

void heapPush(MinHeap *heap, const void *element) {
    assert(heap != NULL);
    assert(element != NULL);
    assert(heap->size >= 0);
    assert(heap->size <= heap->capacity);
    assert(heap->elementSize > 0);
    assert(heap->compare != NULL);
    if (heap->size == INT_MAX) {
        heapError(heap, "Heap is at maximum capacity");
    }

    void *elementCopy = malloc(heap->elementSize);
    if (elementCopy == NULL) {
        heapError(heap, "Could not copy heap element");
    }
    memcpy(elementCopy, element, heap->elementSize);

    if (heap->size == heap->capacity) {
        int newCapacity = heap->capacity == 0 ? 4 : heap->capacity;
        if (heap->capacity != 0) {
            if (heap->capacity > INT_MAX / 2) {
                free(elementCopy);
                heapError(heap, "Heap is at maximum capacity");
            }
            newCapacity = heap->capacity * 2;
        }
        if ((size_t)newCapacity > SIZE_MAX / heap->elementSize) {
            free(elementCopy);
            heapError(heap, "Heap capacity is too large");
        }

        void *newData = realloc(heap->data, (size_t)newCapacity * heap->elementSize);
        if (newData == NULL) {
            free(elementCopy);
            heapError(heap, "Could not grow heap storage");
        }
        heap->data = newData;
        heap->capacity = newCapacity;
    }

    int index = heap->size++;
    while (index > 0) {
        int parent = (index - 1) / 2;
        void *parentElement = heapElement(heap, parent);
        if (heap->compare(elementCopy, parentElement) >= 0) {
            break;
        }
        memcpy(heapElement(heap, index), parentElement, heap->elementSize);
        index = parent;
    }
    memcpy(heapElement(heap, index), elementCopy, heap->elementSize);
    free(elementCopy);
}

void heapPop(MinHeap *heap, void *result) {
    assert(heap != NULL);
    assert(heap->size >= 0);
    assert(heap->size <= heap->capacity);
    assert(heap->elementSize > 0);
    assert(heap->compare != NULL);
    if (heap->size == 0) {
        heapError(heap, "Cannot pop from an empty heap");
    }
    if (result != NULL) {
        memcpy(result, heap->data, heap->elementSize);
    }
    if (heap->size == 1) {
        heap->size = 0;
        return;
    }

    --heap->size;

    int index = 0;
    while (2 * index + 1 < heap->size) {
        int left = 2 * index + 1;
        int right = left + 1;
        int smallest = left;

        if (right < heap->size &&
            heap->compare(heapElement(heap, right), heapElement(heap, left)) < 0) {
            smallest = right;
        }
        if (heap->compare(heapElement(heap, heap->size), heapElement(heap, smallest)) <= 0) {
            break;
        }

        memcpy(heapElement(heap, index), heapElement(heap, smallest), heap->elementSize);
        index = smallest;
    }

    memcpy(heapElement(heap, index), heapElement(heap, heap->size), heap->elementSize);
}

const void *heapPeek(const MinHeap *heap) {
    return heap->size == 0 ? NULL : heap->data;
}

int heapEmpty(const MinHeap *heap) {
    return heap->size == 0;
}

void heapFree(MinHeap *heap) {
    free(heap->data);
    heap->data = NULL;
    heap->size = 0;
    heap->capacity = 0;
}