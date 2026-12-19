/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The core as one translation unit: what one file calls in another, a step's
 * callbacks into the tree and the sweep included, is inlined across files, as
 * the Zig library was compiled whole. The files stay the source; this is
 * what the build compiles. */
#define PH_UNITY
#include "fluxion_physics_trig.c"
#include "fluxion_physics_shape.c"
#include "fluxion_physics_collide.c"
#include "fluxion_physics_continuous.c"
#include "fluxion_physics_tree.c"
#include "fluxion_physics_store.c"
#include "fluxion_physics_contact.c"
#include "fluxion_physics_joint.c"
#include "fluxion_physics_world.c"
#include "fluxion_physics_step.c"
#include "fluxion_physics_query.c"
