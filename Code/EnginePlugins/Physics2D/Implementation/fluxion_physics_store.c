/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Where things are kept: growing arrays, the handle tables, and two open
 * addressing maps - counts by a body pair, and touching pairs of shapes. */
#include "fluxion_physics_internal.h"

PH_FN bool ph_reserve(void **items, uint32_t *capacity, size_t need, size_t size) {
    if (need <= *capacity) return true;
    if (need > UINT32_MAX / 2) return false;
    size_t grown = *capacity ? (size_t)*capacity * 2 : 16;
    while (grown < need) grown *= 2;
    void *moved = realloc(*items, grown * size);
    if (!moved) return false;
    *items = moved;
    *capacity = (uint32_t)grown;
    return true;
}

#define LINE 64

/* The block as allocated is kept just before the aligned one. */
PH_FN bool ph_reserve_lines(void **items, uint32_t *capacity, size_t need, size_t size) {
    if (need <= *capacity) return true;
    if (need > UINT32_MAX / 2) return false;
    size_t grown = *capacity ? (size_t)*capacity * 2 : 16;
    while (grown < need) grown *= 2;
    uint8_t *block = malloc(grown * size + LINE + sizeof(void *));
    if (!block) return false;
    uint8_t *at = block + sizeof(void *) + LINE - ((uintptr_t)(block + sizeof(void *)) & (LINE - 1));
    memcpy(at - sizeof(void *), &block, sizeof block);
    if (*items) {
        memcpy(at, *items, (size_t)*capacity * size);
        ph_free_lines(*items);
    }
    *items = at;
    *capacity = (uint32_t)grown;
    return true;
}

PH_FN void ph_free_lines(void *items) {
    if (!items) return;
    void *block;
    memcpy(&block, (uint8_t *)items - sizeof(void *), sizeof block);
    free(block);
}

/* ---- Handle tables ---------------------------------------------------------- */

PH_FN bool ph_table_add(ph_table *t, void **values, uint32_t *values_capacity, size_t size, uint64_t *out) {
    if (t->first_free == FX_ID_END) {
        size_t need = (size_t)t->count + 1;
        if (!ph_reserve_lines(values, values_capacity, need, size)) return false;
        if (!PH_RESERVE(t->meta, t->capacity, need)) return false;
    }
    fx_id_table v = ph_view(t);
    if (fx_id_table_add_unchecked(&v, out) != FX_ID_OK) return false;
    t->count = (uint32_t)v.count;
    t->live = (uint32_t)v.live;
    t->first_free = v.first_free;
    return true;
}

PH_FN void ph_table_remove(ph_table *t, uint64_t h) {
    fx_id_table v = ph_view(t);
    if (fx_id_table_remove_unchecked(&v, h) != FX_ID_OK) return;
    t->live = (uint32_t)v.live;
    t->first_free = v.first_free;
}

PH_FN bool ph_table_next(const ph_table *t, size_t *cursor, uint64_t *out) {
    fx_id_table v = ph_view(t);
    return fx_id_table_next_unchecked(&v, cursor, out) == FX_ID_OK;
}

/* ---- Counts by body pair ------------------------------------------------------ */

#define EMPTY_KEY UINT64_MAX

static inline uint32_t hash64(uint64_t k, uint32_t mask) {
    k ^= k >> 33;
    k *= 0xff51afd7ed558ccdull;
    k ^= k >> 33;
    return (uint32_t)k & mask;
}

PH_FN void count_map_free(count_map *m) {
    free(m->keys);
    free(m->values);
    memset(m, 0, sizeof *m);
}

static uint32_t count_find(const count_map *m, uint64_t key) {
    uint32_t mask = m->capacity - 1;
    for (uint32_t i = hash64(key, mask);; i = (i + 1) & mask) {
        if (m->keys[i] == key || m->keys[i] == EMPTY_KEY) return i;
    }
}

static bool count_grow(count_map *m) {
    uint32_t capacity = m->capacity ? m->capacity * 2 : 16;
    uint64_t *keys = malloc(sizeof *keys * capacity);
    uint32_t *values = malloc(sizeof *values * capacity);
    if (!keys || !values) {
        free(keys);
        free(values);
        return false;
    }
    for (uint32_t i = 0; i < capacity; i++) keys[i] = EMPTY_KEY;
    count_map old = *m;
    m->keys = keys;
    m->values = values;
    m->capacity = capacity;
    for (uint32_t i = 0; i < old.capacity; i++) {
        if (old.keys[i] == EMPTY_KEY) continue;
        uint32_t at = count_find(m, old.keys[i]);
        m->keys[at] = old.keys[i];
        m->values[at] = old.values[i];
    }
    free(old.keys);
    free(old.values);
    return true;
}

PH_FN bool count_map_add(count_map *m, uint64_t key) {
    if ((m->count + 1) * 2 > m->capacity && !count_grow(m)) return false;
    uint32_t at = count_find(m, key);
    if (m->keys[at] == key) {
        m->values[at]++;
        return true;
    }
    m->keys[at] = key;
    m->values[at] = 1;
    m->count++;
    return true;
}

PH_FN bool count_map_has(const count_map *m, uint64_t key) {
    return m->count != 0 && m->keys[count_find(m, key)] == key;
}

/* Backward-shift deletion: the run after the hole moves up into it. */
static void count_remove_at(count_map *m, uint32_t hole) {
    uint32_t mask = m->capacity - 1;
    for (uint32_t i = (hole + 1) & mask; m->keys[i] != EMPTY_KEY; i = (i + 1) & mask) {
        uint32_t home = hash64(m->keys[i], mask);
        if (((i - home) & mask) >= ((i - hole) & mask)) {
            m->keys[hole] = m->keys[i];
            m->values[hole] = m->values[i];
            hole = i;
        }
    }
    m->keys[hole] = EMPTY_KEY;
    m->count--;
}

PH_FN void count_map_drop(count_map *m, uint64_t key) {
    if (m->count == 0) return;
    uint32_t at = count_find(m, key);
    if (m->keys[at] != key) return;
    if (--m->values[at] == 0) count_remove_at(m, at);
}

PH_FN void count_map_erase(count_map *m, uint64_t key) {
    if (m->count == 0) return;
    uint32_t at = count_find(m, key);
    if (m->keys[at] == key) count_remove_at(m, at);
}


/* ---- Touching pairs of shapes ------------------------------------------------- */

static inline uint32_t pair_hash(pair_key k, uint32_t mask) {
    return hash64(k.a * 0x9e3779b97f4a7c15ull ^ k.b, mask);
}

PH_FN void contact_map_free(contact_map *m) {
    free(m->keys);
    free(m->values);
    memset(m, 0, sizeof *m);
}

PH_FN void contact_map_clear(contact_map *m) {
    if (m->count) memset(m->keys, 0, sizeof *m->keys * m->capacity);
    m->count = 0;
}

static uint32_t pair_find(const contact_map *m, pair_key key) {
    uint32_t mask = m->capacity - 1;
    for (uint32_t i = pair_hash(key, mask);; i = (i + 1) & mask) {
        if (m->keys[i].a == 0 || (m->keys[i].a == key.a && m->keys[i].b == key.b)) return i;
    }
}

PH_FN stored *contact_map_get(const contact_map *m, pair_key key) {
    if (m->count == 0) return NULL;
    uint32_t at = pair_find(m, key);
    return m->keys[at].a == 0 ? NULL : &m->values[at];
}

static bool pair_grow(contact_map *m) {
    uint32_t capacity = m->capacity ? m->capacity * 2 : 64;
    pair_key *keys = calloc(capacity, sizeof *keys);
    stored *values = malloc(sizeof *values * capacity);
    if (!keys || !values) {
        free(keys);
        free(values);
        return false;
    }
    contact_map old = *m;
    m->keys = keys;
    m->values = values;
    m->capacity = capacity;
    for (uint32_t i = 0; i < old.capacity; i++) {
        if (old.keys[i].a == 0) continue;
        uint32_t at = pair_find(m, old.keys[i]);
        m->keys[at] = old.keys[i];
        m->values[at] = old.values[i];
    }
    free(old.keys);
    free(old.values);
    return true;
}

PH_FN bool contact_map_put(contact_map *m, pair_key key, const stored *value) {
    if ((m->count + 1) * 2 > m->capacity && !pair_grow(m)) return false;
    uint32_t at = pair_find(m, key);
    if (m->keys[at].a == 0) {
        m->keys[at] = key;
        m->count++;
    }
    m->values[at] = *value;
    return true;
}
