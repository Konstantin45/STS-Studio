#pragma once
struct SetupValues {
    float l[7],a_inverse_k[3];
    uint32_t cycle_us;
    int32_t complementary_a;
};
static_assert(sizeof(SetupValues)==48,"exact source setup payload");
