#include "assg.h"

#include <ctype.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void fail(const char *message)
{
    fprintf(stderr, "%s\n", message);
    exit(EXIT_FAILURE);
}

static void *resize_array(void *data, size_t count, size_t element_size)
{
    if (count > SIZE_MAX / element_size)
        fail("Allocation size is too large.");
    void *resized = realloc(data, count * element_size);
    if (resized == NULL)
        fail("Unable to allocate memory.");
    return resized;
}

static int checked_cost(long long cost)
{
    if (cost < INT_MIN || cost > INT_MAX)
        fail("Cost exceeds the range supported by Node.");
    return (int)cost;
}

/* Both lists own their nodes. Extraction transfers ownership to the caller;
 * adding that node to the closed list transfers ownership to that list. */
static void reserve_nodes(Node ***data, int size, int *capacity)
{
    if (size < *capacity)
        return;
    if (*capacity == INT_MAX)
        fail("Too many nodes.");
    int next = *capacity == 0 ? 16 :
               (*capacity > INT_MAX / 2 ? INT_MAX : *capacity * 2);
    *data = resize_array(*data, (size_t)next, sizeof **data);
    *capacity = next;
}

static bool precedes(const Node *a, const Node *b)
{
    if (a->f != b->f)
        return a->f < b->f;
    if (a->h != b->h)
        return a->h < b->h;
    if (a->x != b->x)
        return a->x < b->x;
    return a->y < b->y;
}

static void swap_nodes(Node **a, Node **b)
{
    Node *temporary = *a;
    *a = *b;
    *b = temporary;
}

Node *create_node(int x, int y, int g, int h, Node *parent)
{
    Node *node = resize_array(NULL, 1, sizeof *node);
    *node = (Node){x, y, g, h, checked_cost((long long)g + h), parent};
    return node;
}

void heap_init(MinHeap *heap)
{
    *heap = (MinHeap){NULL, 0, 0};
}

void heapify_up(MinHeap *heap, int index)
{
    while (index > 0) {
        int parent = (index - 1) / 2;
        if (!precedes(heap->data[index], heap->data[parent]))
            break;
        swap_nodes(&heap->data[index], &heap->data[parent]);
        index = parent;
    }
}

void heapify_down(MinHeap *heap, int index)
{
    /* A node has a left child exactly when index < size / 2. */
    while (index < heap->size / 2) {
        int child = index * 2 + 1;
        if (child + 1 < heap->size &&
            precedes(heap->data[child + 1], heap->data[child]))
            ++child;
        if (!precedes(heap->data[child], heap->data[index]))
            break;
        swap_nodes(&heap->data[index], &heap->data[child]);
        index = child;
    }
}

void heap_insert(MinHeap *heap, Node *node)
{
    reserve_nodes(&heap->data, heap->size, &heap->capacity);
    int index = heap->size++;
    heap->data[index] = node;
    heapify_up(heap, index);
}

Node *heap_extract_min(MinHeap *heap)
{
    if (heap_is_empty(heap))
        return NULL;
    Node *node = heap->data[0];
    --heap->size;
    if (heap->size > 0) {
        heap->data[0] = heap->data[heap->size];
        heapify_down(heap, 0);
    }
    return node;
}

int heap_find(const MinHeap *heap, int x, int y)
{
    for (int i = 0; i < heap->size; ++i)
        if (heap->data[i]->x == x && heap->data[i]->y == y)
            return i;
    return -1;
}

void heap_decrease_key(MinHeap *heap, int index, int new_g, int new_h)
{
    if (index < 0 || index >= heap->size)
        return;
    Node *node = heap->data[index];
    node->g = new_g;
    node->h = new_h;
    node->f = checked_cost((long long)new_g + new_h);
    heapify_up(heap, index);
}

bool heap_is_empty(const MinHeap *heap)
{
    return heap->size == 0;
}

void heap_free(MinHeap *heap)
{
    for (int i = 0; i < heap->size; ++i)
        free(heap->data[i]);
    free(heap->data);
    heap_init(heap);
}

void closed_list_init(ClosedList *list)
{
    *list = (ClosedList){NULL, 0, 0};
}

void closed_list_add(ClosedList *list, Node *node)
{
    reserve_nodes(&list->data, list->size, &list->capacity);
    list->data[list->size++] = node;
}

bool closed_list_contains(const ClosedList *list, int x, int y)
{
    for (int i = 0; i < list->size; ++i)
        if (list->data[i]->x == x && list->data[i]->y == y)
            return true;
    return false;
}

void closed_list_free(ClosedList *list)
{
    for (int i = 0; i < list->size; ++i)
        free(list->data[i]);
    free(list->data);
    closed_list_init(list);
}

/* Read a nonempty line and trim surrounding whitespace, including CRLF. */
static bool read_line(char *line, size_t capacity)
{
    while (fgets(line, (int)capacity, stdin) != NULL) {
        size_t first = 0;
        size_t length = strlen(line);
        while (first < length && isspace((unsigned char)line[first]))
            ++first;
        while (length > first && isspace((unsigned char)line[length - 1]))
            --length;
        line[length] = '\0';
        memmove(line, line + first, length - first + 1);
        if (line[0] != '\0')
            return true;
    }
    return false;
}

int main(void)
{
    MinHeap open;
    ClosedList closed;
    heap_init(&open);
    closed_list_init(&closed);
    char line[256];
    bool inserting = true;

    while (read_line(line, sizeof line)) {
        int x, y, g, h;
        char target;
        if (strcmp(line, "[O] Insert:") == 0 ||
            strcmp(line, "Commands:") == 0)
            continue;
        if (strcmp(line, "done") == 0) {
            inserting = false;
            continue;
        }
        if (inserting) {
            if (sscanf(line, "%d , %d , %d , %d", &x, &y, &g, &h) == 4)
                heap_insert(&open, create_node(x, y, g, h, NULL));
        } else if (strcmp(line, "[O] Extract") == 0) {
            Node *node = heap_extract_min(&open);
            if (node != NULL) {
                closed_list_add(&closed, node);
                printf("Extracted Node (%d, %d), f = %d, g = %d, h = %d\n",
                       node->x, node->y, node->f, node->g, node->h);
            }
        } else if (strcmp(line, "[O] IsEmpty") == 0) {
            puts(heap_is_empty(&open) ? "True" : "False");
        } else if (strcmp(line, "[C] IsEmpty") == 0) {
            puts(closed.size == 0 ? "True" : "False");
        } else if (sscanf(line, "[%c] Find ( %d , %d )", &target, &x, &y) == 3) {
            bool found = target == 'O' ? heap_find(&open, x, y) >= 0 :
                         closed_list_contains(&closed, x, y);
            printf("Node (%d, %d) has %sbeen found\n", x, y,
                   found ? "" : "not ");
        } else if (sscanf(line, "[O] DecreaseKey ( %d , %d ), new_g = %d",
                          &x, &y, &g) == 3) {
            int index = heap_find(&open, x, y);
            if (index >= 0) {
                Node *node = open.data[index];
                heap_decrease_key(&open, index, g, node->h);
                printf("Decreased key for Node (%d, %d): f = %d, g = %d, h = %d\n",
                       x, y, node->f, node->g, node->h);
            }
        }
    }
    heap_free(&open);
    closed_list_free(&closed);
    return EXIT_SUCCESS;
}
