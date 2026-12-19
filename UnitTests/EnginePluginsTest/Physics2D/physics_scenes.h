/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#ifndef PHYSICS_SCENES_H
#define PHYSICS_SCENES_H

#include "fluxion_physics.h"
#include "fluxion_jobs.h"

/* Runs the scenes on one thread and on four, each against the Zig trace. */
void physics_scenes_check(const char *fixture);

#endif
