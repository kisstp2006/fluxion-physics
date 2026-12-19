/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The level's shapes in a tree of boxes (Box2D's dynamic tree, kept balanced
 * by rotations), so what is near a box or along a ray is found without
 * looking at everything. */
#include "fluxion_physics_internal.h"

#define STACK_DEPTH 128

static inline bool is_leaf(const tree_node *n) { return n->child1 == PH_NULL_NODE; }

PH_FN void tree_free(tree *t) {
    ph_free_lines(t->nodes);
    memset(t, 0, sizeof *t);
    t->root = t->free = PH_NULL_NODE;
}

static bool allocate(tree *t, uint32_t *out) {
    if (t->free != PH_NULL_NODE) {
        *out = t->free;
        t->free = t->nodes[*out].parent;
        return true;
    }
    if (t->count == t->capacity && !ph_reserve_lines((void **)&t->nodes, &t->capacity, (size_t)t->count + 1, sizeof *t->nodes))
        return false;
    *out = t->count++;
    return true;
}

static void release(tree *t, uint32_t index) {
    tree_node *n = &t->nodes[index];
    n->parent = t->free;
    n->child1 = n->child2 = PH_NULL_NODE;
    n->height = -1;
    t->free = index;
}

static inline float cost(aabb box) {
    vec2 size = v2_sub(box.max, box.min);
    return 2 * (size.x + size.y);
}

static float descent_cost(const tree *t, uint32_t child, aabb box) {
    const tree_node *n = &t->nodes[child];
    float grown = cost(aabb_join(n->box, box));
    return is_leaf(n) ? grown : grown - cost(n->box);
}

static uint32_t rotate_up(tree *t, uint32_t a, uint32_t up, bool right) {
    tree_node *nodes = t->nodes;
    uint32_t other = right ? nodes[a].child1 : nodes[a].child2;
    uint32_t f = nodes[up].child1, g = nodes[up].child2;
    nodes[up].child1 = a;
    nodes[up].parent = nodes[a].parent;
    nodes[a].parent = up;
    if (nodes[up].parent == PH_NULL_NODE) t->root = up;
    else if (nodes[nodes[up].parent].child1 == a) nodes[nodes[up].parent].child1 = up;
    else nodes[nodes[up].parent].child2 = up;
    uint32_t keep = nodes[f].height > nodes[g].height ? f : g;
    uint32_t give = nodes[f].height > nodes[g].height ? g : f;
    nodes[up].child2 = keep;
    if (right) nodes[a].child2 = give;
    else nodes[a].child1 = give;
    nodes[give].parent = a;
    nodes[a].box = aabb_join(nodes[other].box, nodes[give].box);
    nodes[a].height = 1 + (nodes[other].height > nodes[give].height ? nodes[other].height : nodes[give].height);
    nodes[up].box = aabb_join(nodes[a].box, nodes[keep].box);
    nodes[up].height = 1 + (nodes[a].height > nodes[keep].height ? nodes[a].height : nodes[keep].height);
    return up;
}

static uint32_t balance(tree *t, uint32_t a) {
    tree_node *nodes = t->nodes;
    if (is_leaf(&nodes[a]) || nodes[a].height < 2) return a;
    uint32_t b = nodes[a].child1, c = nodes[a].child2;
    int32_t lean = nodes[c].height - nodes[b].height;
    if (lean > 1) return rotate_up(t, a, c, true);
    if (lean < -1) return rotate_up(t, a, b, false);
    return a;
}

static void refit(tree *t, uint32_t index) {
    while (index != PH_NULL_NODE) {
        index = balance(t, index);
        tree_node *nodes = t->nodes;
        uint32_t a = nodes[index].child1, b = nodes[index].child2;
        nodes[index].height = 1 + (nodes[a].height > nodes[b].height ? nodes[a].height : nodes[b].height);
        nodes[index].box = aabb_join(nodes[a].box, nodes[b].box);
        index = nodes[index].parent;
    }
}

static bool insert_leaf(tree *t, uint32_t leaf) {
    if (t->root == PH_NULL_NODE) {
        t->root = leaf;
        t->nodes[leaf].parent = PH_NULL_NODE;
        return true;
    }
    aabb box = t->nodes[leaf].box;
    uint32_t index = t->root;
    while (!is_leaf(&t->nodes[index])) {
        const tree_node *n = &t->nodes[index];
        float combined = cost(aabb_join(n->box, box));
        float here = 2 * combined;
        float inherited = 2 * (combined - cost(n->box));
        float cost1 = descent_cost(t, n->child1, box) + inherited;
        float cost2 = descent_cost(t, n->child2, box) + inherited;
        if (here < cost1 && here < cost2) break;
        index = cost1 < cost2 ? n->child1 : n->child2;
    }
    uint32_t sibling = index;
    uint32_t old_parent = t->nodes[sibling].parent;
    uint32_t branch;
    if (!allocate(t, &branch)) return false;
    tree_node *nodes = t->nodes;
    nodes[branch].box = aabb_join(box, nodes[sibling].box);
    nodes[branch].parent = old_parent;
    nodes[branch].child1 = sibling;
    nodes[branch].child2 = leaf;
    nodes[branch].height = nodes[sibling].height + 1;
    nodes[sibling].parent = branch;
    nodes[leaf].parent = branch;
    if (old_parent == PH_NULL_NODE) t->root = branch;
    else if (nodes[old_parent].child1 == sibling) nodes[old_parent].child1 = branch;
    else nodes[old_parent].child2 = branch;
    refit(t, nodes[leaf].parent);
    return true;
}

static void remove_leaf(tree *t, uint32_t leaf) {
    if (leaf == t->root) {
        t->root = PH_NULL_NODE;
        return;
    }
    tree_node *nodes = t->nodes;
    uint32_t parent = nodes[leaf].parent, grandparent = nodes[parent].parent;
    uint32_t sibling = nodes[parent].child1 == leaf ? nodes[parent].child2 : nodes[parent].child1;
    if (grandparent == PH_NULL_NODE) {
        t->root = sibling;
        nodes[sibling].parent = PH_NULL_NODE;
        release(t, parent);
        return;
    }
    if (nodes[grandparent].child1 == parent) nodes[grandparent].child1 = sibling;
    else nodes[grandparent].child2 = sibling;
    nodes[sibling].parent = grandparent;
    release(t, parent);
    refit(t, grandparent);
}

PH_FN bool tree_insert(tree *t, aabb box, uint32_t value, uint32_t *proxy) {
    uint32_t leaf;
    /* A branch is the one more node a leaf can need. */
    if (t->free == PH_NULL_NODE && t->count + 2 > t->capacity &&
        !ph_reserve_lines((void **)&t->nodes, &t->capacity, (size_t)t->count + 2, sizeof *t->nodes))
        return false;
    if (!allocate(t, &leaf)) return false;
    tree_node *n = &t->nodes[leaf];
    n->box = box;
    n->parent = PH_NULL_NODE;
    n->child1 = PH_NULL_NODE;
    n->value = value;
    n->height = 0;
    if (!insert_leaf(t, leaf)) {
        release(t, leaf);
        return false;
    }
    t->leaf_count++;
    *proxy = leaf;
    return true;
}

PH_FN void tree_remove(tree *t, uint32_t proxy) {
    remove_leaf(t, proxy);
    release(t, proxy);
    t->leaf_count--;
}

PH_FN bool tree_move(tree *t, uint32_t proxy, aabb box) {
    remove_leaf(t, proxy);
    t->nodes[proxy].box = box;
    return insert_leaf(t, proxy);
}

PH_FN void tree_query(const tree *t, aabb box, tree_visit_fn visit, void *context) {
    if (t->root == PH_NULL_NODE) return;
    uint32_t stack[STACK_DEPTH];
    size_t top = 1;
    stack[0] = t->root;
    while (top > 0) {
        const tree_node *n = &t->nodes[stack[--top]];
        if (!aabb_overlaps(n->box, box)) continue;
        if (is_leaf(n)) {
            if (!visit(context, n->value)) return;
        } else if (top + 2 <= STACK_DEPTH) {
            stack[top] = n->child1;
            stack[top + 1] = n->child2;
            top += 2;
        }
    }
}

static aabb ray_box(vec2 origin, vec2 translation, float fraction) {
    vec2 end = v2_mul_add(origin, translation, fraction);
    aabb b = { v2_min(origin, end), v2_max(origin, end) };
    return b;
}

PH_FN void tree_ray_cast(const tree *t, vec2 origin, vec2 translation, float max_fraction, tree_ray_fn visit, void *context) {
    if (t->root == PH_NULL_NODE) return;
    float length = v2_len(translation);
    if (length == 0) return;
    vec2 across = cross_sv(1, v2_scale(translation, 1 / length));
    vec2 across_abs = v2_abs(across);
    float fraction = max_fraction;
    aabb reach = ray_box(origin, translation, fraction);
    uint32_t stack[STACK_DEPTH];
    size_t top = 1;
    stack[0] = t->root;
    while (top > 0) {
        const tree_node *n = &t->nodes[stack[--top]];
        if (!aabb_overlaps(n->box, reach)) continue;
        float sep = ph_abs(v2_dot(across, v2_sub(origin, aabb_center(n->box)))) - v2_dot(across_abs, aabb_extent(n->box));
        if (sep > 0) continue;
        if (is_leaf(n)) {
            float hit = visit(context, n->value, fraction);
            if (hit == 0) return;
            if (hit > 0 && hit < fraction) {
                fraction = hit;
                reach = ray_box(origin, translation, fraction);
            }
        } else if (top + 2 <= STACK_DEPTH) {
            stack[top] = n->child1;
            stack[top + 1] = n->child2;
            top += 2;
        }
    }
}
