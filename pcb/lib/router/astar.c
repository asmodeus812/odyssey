/* Finds the cheapest path for a copper connection. route_pf.py calls astar(), through ctypes.
 *
 * The board is a grid of cells on 2 layers, its front and its back. A path goes from a cell to one
 * of the 8 around it, or through a via (a plated hole) to the same cell of the other layer. Every
 * such move has a price: cells that other connections want cost more, and so do vias and bends.
 *
 * The search is the well-known A* ("A star") method:
 * 1. Start with a to-do list of the places where the path may begin, at cost 0.
 * 2. Take the most promising place off the list: the one with the lowest sum of the cost to get
 *    there and the distance still to go (the estimate).
 * 3. If it is a target, done: follow the steps back to the start.
 * 4. Otherwise look at each place one move further. If this is the cheapest way to it so far,
 *    remember that, and put the place on the list. Go on with 2.
 *
 * Numbering: a cell is row * width + column. A node is a cell on a layer: the cells of the front
 * come first, then those of the back, so node = layer * (width * height) + cell.
 *
 * Build: gcc -O2 -shared -fPIC -o libastar.so astar.c
 */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#define FIRST_CAPACITY (1 << 16)
#define STRAIGHT_MOVES 4
#define MOVES 8
#define NO_DIRECTION -1
#define NO_NODE -1

static const int ROW_STEP[MOVES] = {-1, 1, 0, 0, -1, -1, 1, 1};
static const int COL_STEP[MOVES] = {0, 0, -1, 1, -1, 1, -1, 1};
static const float MOVE_LENGTH[MOVES] = {
    1, 1, 1, 1, 1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f,
};

/* ---------------------------------------------------------------- heap
 * The to-do list, kept as a binary heap: an array in which every item comes after its parent, item
 * (i - 1) / 2, so that the lowest estimate is always in front and cheap to find. The order in which
 * it returns equal estimates decides between equally good paths, so changing it changes the routed
 * boards. */
typedef struct {
    float estimate;
    int32_t node;
} HeapItem;

/* ---------------------------------------------------------------- workspace
 * A search's own memory: its to-do list and its node records. Each search that runs at the same time
 * as others needs a workspace of its own (workspace_new); one is reused for search after search. */
typedef struct {
    HeapItem *heap;
    long heap_capacity, heap_size;
    float *path_cost;     /* cheapest cost found so far; INFINITY: not reached */
    int32_t *came_from;   /* previous node on that path */
    int8_t *arrived_by;   /* move that led here; NO_DIRECTION: source or via */
    long node_capacity;
    int32_t *reached;     /* the nodes this search reached, to reset after it */
    long reached_capacity, reached_count;
} Workspace;

void *workspace_new(void)
{
    return calloc(1, sizeof(Workspace));
}

void workspace_free(void *memory)
{
    Workspace *w = memory;
    if (w) {
        free(w->heap);
        free(w->path_cost);
        free(w->came_from);
        free(w->arrived_by);
        free(w->reached);
        free(w);
    }
}

static void heap_push(Workspace *w, float estimate, int32_t node)
{
    if (w->heap_size >= w->heap_capacity) {
        w->heap_capacity = w->heap_capacity ? w->heap_capacity * 2 : FIRST_CAPACITY;
        w->heap = realloc(w->heap, w->heap_capacity * sizeof(HeapItem));
    }
    HeapItem *heap = w->heap;
    long i = w->heap_size++;
    while (i > 0) {
        long parent = (i - 1) / 2;
        if (heap[parent].estimate <= estimate) break;
        heap[i] = heap[parent];
        i = parent;
    }
    heap[i].estimate = estimate;
    heap[i].node = node;
}

static int32_t heap_pop(Workspace *w)
{
    HeapItem *heap = w->heap;
    const long heap_size = --w->heap_size;
    int32_t top = heap[0].node;
    HeapItem last = heap[heap_size];
    long i = 0;
    for (;;) {
        long left = 2 * i + 1, right = left + 1;
        long smallest = i;
        float smallest_estimate = last.estimate;
        if (left < heap_size && heap[left].estimate < smallest_estimate) {
            smallest = left;
            smallest_estimate = heap[left].estimate;
        }
        if (right < heap_size && heap[right].estimate < smallest_estimate) smallest = right;
        if (smallest == i) break;
        heap[i] = heap[smallest];
        i = smallest;
    }
    heap[i] = last;
    return top;
}

/* ---------------------------------------------------------------- node records
 * Kept between searches, as allocating them for every search would be slow: a search resets only
 * the nodes it reached. */
static void reserve_nodes(Workspace *w, long count)
{
    if (w->node_capacity < count) {
        free(w->path_cost);
        free(w->came_from);
        free(w->arrived_by);
        w->path_cost = malloc(count * sizeof(float));
        w->came_from = malloc(count * sizeof(int32_t));
        w->arrived_by = malloc(count);
        for (long node = 0; node < count; node++) w->path_cost[node] = INFINITY;
        w->node_capacity = count;
    }
}

static void mark_reached(Workspace *w, int32_t node)
{
    if (w->reached_count >= w->reached_capacity) {
        w->reached_capacity = w->reached_capacity ? w->reached_capacity * 2 : FIRST_CAPACITY;
        w->reached = realloc(w->reached, w->reached_capacity * sizeof(int32_t));
    }
    w->reached[w->reached_count++] = node;
}

static void forget_reached(Workspace *w)
{
    for (long k = 0; k < w->reached_count; k++) w->path_cost[w->reached[k]] = INFINITY;
    w->reached_count = 0;
}

static inline void record(Workspace *w, int32_t node, float cost, int32_t from, int direction)
{
    w->path_cost[node] = cost;
    w->came_from[node] = from;
    w->arrived_by[node] = direction;
}

/* ---------------------------------------------------------------- search */
typedef struct {
    const int32_t *col, *row;
    int count;
} Goals;

/* The length of the shortest path of straight and 45 degree moves to the nearest goal, in cells. */
static inline float distance_to_goal(int row, int col, const Goals *goals)
{
    float nearest = INFINITY;
    for (int k = 0; k < goals->count; k++) {
        float rows = fabsf((float)(row - goals->row[k]));
        float cols = fabsf((float)(col - goals->col[k]));
        float longer = rows > cols ? rows : cols;
        float shorter = rows < cols ? rows : cols;
        float distance = longer + 0.41421356f * shorter;
        if (distance < nearest) nearest = distance;
    }
    return nearest;
}

static void push_sources(Workspace *w, const int32_t *sources, int count, long cells, int width,
                         const Goals *goals)
{
    for (int k = 0; k < count; k++) {
        int32_t node = sources[k];
        if (w->path_cost[node] == 0) continue;   /* listed twice */
        record(w, node, 0, NO_NODE, NO_DIRECTION);
        mark_reached(w, node);
        long cell = node % cells;
        heap_push(w, distance_to_goal(cell / width, cell % width, goals), node);
    }
}

/* Offer a node a path through `from`; it is taken if it is cheaper than the node's own. */
static inline void offer(Workspace *w, int32_t node, int row, int col, float cost, int32_t from,
                         int direction, const Goals *goals)
{
    if (cost < w->path_cost[node]) {
        if (w->path_cost[node] == INFINITY) mark_reached(w, node);
        record(w, node, cost, from, direction);
        heap_push(w, cost + distance_to_goal(row, col, goals), node);
    }
}

/* Write the path that ends at `node`, last node first. Returns its length, -1 if it won't fit. */
static int write_path(const Workspace *w, int32_t node, int32_t *out, int out_capacity)
{
    int length = 0;
    while (node != NO_NODE && length >= 0) {
        if (length < out_capacity) {
            out[length++] = node;
            node = w->came_from[node];
        } else {
            length = -1;
        }
    }
    return length;
}

/* The cheapest path from any source to any target.
 *
 * step_cost[node]     price of a step in the node; 0: wall; < 0: no entry, but unlike a wall it
 *                     does not stop a diagonal move past it (another net's clearance, when
 *                     legalising)
 * via_price[cell]     factor on via_cost; <= 0: no via here
 * is_target[node]     1 for the targets
 * goal_col, goal_row  centres of the targets, for the distance estimate
 * max_expand          nodes to look at before giving up
 * out                 receives the path, target first, source last
 *
 * Returns the length of the path, 0 if there is none, -1 if it won't fit in out. */
int astar(void *memory, int width, int height, const float *step_cost, const float *via_price,
          const uint8_t *is_target, const int32_t *sources, int source_count,
          const int32_t *goal_col, const int32_t *goal_row, int goal_count, float via_cost,
          float bend_cost, long max_expand, int32_t *out, int out_capacity)
{
    const long cells = (long)width * height;
    Workspace *w = memory;
    const Goals goals = {goal_col, goal_row, goal_count};
    reserve_nodes(w, 2 * cells);
    w->heap_size = 0;
    push_sources(w, sources, source_count, cells, width, &goals);

    int32_t found = NO_NODE;
    long expanded = 0;
    while (w->heap_size > 0) {
        int32_t node = heap_pop(w);
        if (is_target[node]) {
            found = node;
            break;
        }
        if (++expanded > max_expand) break;

        const int layer = node / cells;
        const long cell = node % cells;
        const int row = cell / width, col = cell % width;
        const float *layer_cost = step_cost + layer * cells;
        const float cost_here = w->path_cost[node];
        const int direction = w->arrived_by[node];

        for (int move = 0; move < MOVES; move++) {
            int to_row = row + ROW_STEP[move], to_col = col + COL_STEP[move];
            if (to_row < 0 || to_row >= height || to_col < 0 || to_col >= width) continue;
            long to_cell = (long)to_row * width + to_col;
            float to_cost = layer_cost[to_cell];
            if (to_cost <= 0) continue;
            int cuts_a_wall_corner = move >= STRAIGHT_MOVES
                && (layer_cost[(long)row * width + to_col] == 0
                    || layer_cost[(long)to_row * width + col] == 0);
            if (cuts_a_wall_corner) continue;
            float step = MOVE_LENGTH[move] * 0.5f * (to_cost + layer_cost[cell]);
            if (direction != NO_DIRECTION && direction != move) step += bend_cost;
            offer(w, layer * cells + to_cell, to_row, to_col, cost_here + step, node, move, &goals);
        }

        int32_t other_side = (1 - layer) * cells + cell;
        if (via_price[cell] > 0 && step_cost[other_side] > 0) {
            float step = via_cost * via_price[cell];
            offer(w, other_side, row, col, cost_here + step, node, NO_DIRECTION, &goals);
        }
    }

    int length = write_path(w, found, out, out_capacity);
    forget_reached(w);
    return length;
}

/* ---------------------------------------------------------------- prices
 * The prices that astar() takes for one net while nets may still overlap (route_pf.py's
 * Router.shared_costs): a step in a node costs (1 + history) * (1 + pressure * claims), a via
 * (1 + via history) * (1 + pressure * via claims), 0 where the board has no room for that net. Worked
 * out as numpy does it there, rounding included: 1 + history in float, the rest in double, the
 * result rounded to float. So no fused multiply-add.
 *
 * fixed_track[node], fixed_via[node]  FREE (0), BLOCKED or the only net that may have copper there
 * claims[node], via_claims[node]      how many nets claim the node against this net's tracks, vias
 * own, own_count                      nodes this net claims itself in claims (once each): they count
 *                                     one less, as if it were lifted
 * own_via, own_via_count, own_vias    cells it claims in via_claims, and on how many layers */
__attribute__((optimize("fp-contract=off")))
static inline float price(float history, double pressure, int claims)
{
    const float base = 1.0f + history;
    const double crowding = 1.0 + pressure * (double)claims;
    return (float)((double)base * crowding);
}

__attribute__((optimize("fp-contract=off")))
void shared_prices(long cells, int32_t net, double pressure, const int32_t *fixed_track,
                   const int32_t *fixed_via, const float *history, const int16_t *claims,
                   const float *via_history, const int16_t *via_claims, const int32_t *own,
                   long own_count, const int32_t *own_via, const int32_t *own_vias,
                   long own_via_count, float *steps, float *vias)
{
    for (long node = 0; node < 2 * cells; node++) {
        const int32_t owner = fixed_track[node];
        steps[node] = owner == 0 || owner == net ? price(history[node], pressure, claims[node]) : 0.0f;
    }
    for (long k = 0; k < own_count; k++) {
        const int32_t node = own[k], owner = fixed_track[node];
        if (owner == 0 || owner == net) steps[node] = price(history[node], pressure, claims[node] - 1);
    }
    for (long cell = 0; cell < cells; cell++) {
        const int32_t front = fixed_via[cell], back = fixed_via[cells + cell];
        const int open = (front == 0 || front == net) && (back == 0 || back == net);
        const int16_t count = (int16_t)(via_claims[cell] + via_claims[cells + cell]);
        vias[cell] = open ? price(via_history[cell], pressure, count) : 0.0f;
    }
    for (long k = 0; k < own_via_count; k++) {
        const long cell = own_via[k];
        const int32_t front = fixed_via[cell], back = fixed_via[cells + cell];
        if ((front == 0 || front == net) && (back == 0 || back == net)) {
            const int16_t count = (int16_t)(via_claims[cell] + via_claims[cells + cell] - own_vias[k]);
            vias[cell] = price(via_history[cell], pressure, count);
        }
    }
}

/* ---------------------------------------------------------------- claims
 * The nodes that copper centred on some nodes keeps other copper's centre out of (route_pf.py's
 * Router.claims_of): each centre, on its layer, plus each offset of its disk (disk_of: which of the
 * disks, which lie in disks from disk_start[k] to disk_start[k + 1]); sorted and each once, those
 * outside the grid left out. marks: 2 * cells bytes of 0, left so again. Returns how many it wrote
 * to out, -1 if they won't fit. */
static int compare_nodes(const void *a, const void *b)
{
    const int64_t x = *(const int64_t *)a, y = *(const int64_t *)b;
    return (x > y) - (x < y);
}

long claimed_nodes(long cells, const int64_t *centres, const int64_t *layer_of,
                   const int8_t *disk_of, long centre_count, const int64_t *disks,
                   const int64_t *disk_start, uint8_t *marks, int64_t *out, long out_capacity)
{
    long count = 0;
    for (long k = 0; k < centre_count; k++) {
        const int64_t base = layer_of[k] * cells + centres[k];
        for (long d = disk_start[disk_of[k]]; d < disk_start[disk_of[k] + 1]; d++) {
            const int64_t node = base + disks[d];
            if (node >= 0 && node < 2 * cells && !marks[node]) {
                marks[node] = 1;
                if (count < out_capacity) out[count] = node;
                count++;
            }
        }
    }
    const long written = count < out_capacity ? count : out_capacity;
    for (long k = 0; k < written; k++) marks[out[k]] = 0;
    if (count > out_capacity) {  /* some marks were not listed: clear them all */
        for (long node = 0; node < 2 * cells; node++) marks[node] = 0;
        return -1;
    }
    qsort(out, count, sizeof(int64_t), compare_nodes);
    return count;
}
