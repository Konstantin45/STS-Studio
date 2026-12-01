#pragma once
#include <stdbool.h>
struct sp_profile;
/* Finite payload/table shape only. Host admits calibrations; core construction
 * and execution separately guard the arithmetic actually used. */
bool sp_profile_validate(const struct sp_profile *);
