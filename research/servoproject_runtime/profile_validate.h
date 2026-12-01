#pragma once
#include <stdbool.h>
struct sp_profile;
/* Arithmetic-domain checks, not a calibration quality/accuracy decision. */
bool sp_profile_validate(const struct sp_profile *);
