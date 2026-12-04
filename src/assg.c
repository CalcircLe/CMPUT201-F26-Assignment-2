#include "assg.h"

#include <ctype.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Computed once from the grid corners, before creating any search nodes. */
static long long heuristic_max = 0;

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

static int weighted_cost(int g, int h)
{
    /* floor(5 - 4*h/Hmax), using exact integer arithmetic. A one-cell
     * grid has Hmax == 0 and its only cell is the goal (weight 5). */
    long long weight = heuristic_max == 0 ? 5 :
                       (5 * heuristic_max - 4LL * h) / heuristic_max;
    return checked_cost(g + weight * h);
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
    *node = (Node){x, y, g, h, weighted_cost(g, h), parent};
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
    node->f = weighted_cost(new_g, new_h);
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

typedef struct {
    int x, y, width, height;
} Wall;

typedef struct {
    int start_x, start_y, end_x, end_y;
    long long min_x, min_y, max_x, max_y;
    Wall *walls;
    size_t wall_count, wall_capacity;
} Grid;

static void include_point(Grid *grid, long long x, long long y)
{
    if (x < grid->min_x) grid->min_x = x;
    if (x > grid->max_x) grid->max_x = x;
    if (y < grid->min_y) grid->min_y = y;
    if (y > grid->max_y) grid->max_y = y;
}

static bool read_setup(Grid *grid)
{
    char line[256];
    puts("Start:");
    if (!read_line(line, sizeof line) ||
        sscanf(line, "( %d , %d )", &grid->start_x, &grid->start_y) != 2)
        return false;
    printf("(%d, %d)\n", grid->start_x, grid->start_y);
    puts("End:");
    if (!read_line(line, sizeof line) ||
        sscanf(line, "( %d , %d )", &grid->end_x, &grid->end_y) != 2)
        return false;
    printf("(%d, %d)\n", grid->end_x, grid->end_y);
    grid->min_x = grid->max_x = grid->start_x;
    grid->min_y = grid->max_y = grid->start_y;
    include_point(grid, grid->end_x, grid->end_y);

    puts("Walls:");
    while (read_line(line, sizeof line)) {
        if (strcmp(line, "done") == 0) {
            puts("done");
            return true;
        }
        Wall wall;
        if (sscanf(line, "( %d , %d ), %d , %d",
                   &wall.x, &wall.y, &wall.width, &wall.height) != 4 ||
            wall.width <= 0 || wall.height <= 0)
            return false;
        if (grid->wall_count == grid->wall_capacity) {
            if (grid->wall_capacity > SIZE_MAX / 2)
                fail("Too many walls.");
            size_t next = grid->wall_capacity == 0 ? 8 : grid->wall_capacity * 2;
            grid->walls = resize_array(grid->walls, next, sizeof *grid->walls);
            grid->wall_capacity = next;
        }
        grid->walls[grid->wall_count++] = wall;
        include_point(grid, wall.x, wall.y);
        include_point(grid, (long long)wall.x + wall.width - 1,
                      (long long)wall.y + wall.height - 1);
        printf("(%d, %d), %d, %d\n", wall.x, wall.y, wall.width, wall.height);
    }
    return false;
}

/* Store rectangles instead of allocating a cell for every point in the grid. */
static bool is_wall(const Grid *grid, long long x, long long y)
{
    for (size_t i = 0; i < grid->wall_count; ++i) {
        const Wall *wall = &grid->walls[i];
        if (x >= wall->x && x < (long long)wall->x + wall->width &&
            y >= wall->y && y < (long long)wall->y + wall->height)
            return true;
    }
    return false;
}

static int manhattan(int x, int y, int end_x, int end_y)
{
    return checked_cost(llabs((long long)x - end_x) +
                        llabs((long long)y - end_y));
}

static void print_path(const Node *goal, const Grid *grid)
{
    size_t length = 0;
    for (const Node *node = goal; node != NULL; node = node->parent)
        ++length;
    const Node **path = resize_array(NULL, length, sizeof *path);
    size_t index = length;
    for (const Node *node = goal; node != NULL; node = node->parent)
        path[--index] = node;
    puts("Path:");
    for (size_t i = 0; i < length; ++i)
        printf("%s(%lld, %lld)", i == 0 ? "" : " ",
               grid->min_x + path[i]->x, grid->min_y + path[i]->y);
    putchar('\n');
    free(path);
}

static void search(const Grid *grid)
{
    MinHeap open;
    ClosedList closed;
    heap_init(&open);
    closed_list_init(&closed);
    puts("Start Search:");
    if (is_wall(grid, grid->start_x, grid->start_y)) {
        puts("F");
        return;
    }
    /* Nodes use offsets from the southwest corner. Translation preserves
     * Manhattan distances and tie-breaking, even if walls extend past INT_MAX.
     * Convert back to world coordinates only for wall checks and output. */
    int start_x = checked_cost(grid->start_x - grid->min_x);
    int start_y = checked_cost(grid->start_y - grid->min_y);
    int end_x = checked_cost(grid->end_x - grid->min_x);
    int end_y = checked_cost(grid->end_y - grid->min_y);
    long long width = grid->max_x - grid->min_x + 1;
    long long height = grid->max_y - grid->min_y + 1;
    heap_insert(&open, create_node(start_x, start_y, 0,
                manhattan(start_x, start_y, end_x, end_y), NULL));

    const int dx[] = {-1, 1, 0, 0};
    const int dy[] = {0, 0, 1, -1};
    while (!heap_is_empty(&open)) {
        Node *current = heap_extract_min(&open);
        closed_list_add(&closed, current);
        printf("(%lld, %lld)\n", grid->min_x + current->x,
               grid->min_y + current->y);
        if (current->x == end_x && current->y == end_y) {
            puts("G");
            print_path(current, grid);
            break;
        }
        for (int direction = 0; direction < 4; ++direction) {
            /* Do boundary arithmetic before converting back to Node's int. */
            long long nx = (long long)current->x + dx[direction];
            long long ny = (long long)current->y + dy[direction];
            if (nx < 0 || nx >= width || ny < 0 || ny >= height ||
                is_wall(grid, grid->min_x + nx, grid->min_y + ny))
                continue;
            if (nx < INT_MIN || nx > INT_MAX || ny < INT_MIN || ny > INT_MAX)
                fail("Coordinate exceeds the range supported by Node.");
            int x = (int)nx, y = (int)ny;
            if (closed_list_contains(&closed, x, y))
                continue;
            int g = checked_cost((long long)current->g + 1);
            int index = heap_find(&open, x, y);
            if (index < 0) {
                heap_insert(&open, create_node(x, y, g,
                            manhattan(x, y, end_x, end_y), current));
            } else if (g < open.data[index]->g) {
                Node *neighbor = open.data[index];
                neighbor->parent = current;
                heap_decrease_key(&open, index, g, neighbor->h);
            }
        }
        puts(heap_is_empty(&open) ? "F" : "P");
    }
    /* Parents are borrowed references; free each node only through its list. */
    heap_free(&open);
    closed_list_free(&closed);
}

int main(void)
{
    Grid grid = {0};
    if (!read_setup(&grid)) {
        free(grid.walls);
        fprintf(stderr, "Invalid or incomplete setup.\n");
        return EXIT_FAILURE;
    }
    printf("SW Corner:\n(%lld, %lld), %lld, %lld\n", grid.min_x, grid.min_y,
           grid.max_x - grid.min_x + 1, grid.max_y - grid.min_y + 1);
    long long corner_x[] = {grid.min_x, grid.max_x};
    long long corner_y[] = {grid.min_y, grid.max_y};
    for (int x = 0; x < 2; ++x) {
        for (int y = 0; y < 2; ++y) {
            long long distance = llabs(corner_x[x] - grid.end_x) +
                                 llabs(corner_y[y] - grid.end_y);
            if (distance > heuristic_max)
                heuristic_max = distance;
        }
    }
    search(&grid);
    free(grid.walls);
    return EXIT_SUCCESS;
}
