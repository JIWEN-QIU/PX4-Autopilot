#pragma once
#include <cstring>
namespace runwaytakeoff {
// Internal origin marker on the unused param2 of Phase5-generated DO_GO_AROUND.
// It grants no authority; it only makes an automatic request more restrictive.
struct Phase5GoAroundGuard {
    static constexpr float SOURCE_MARKER = 505.0f;
    static bool refuse(float marker, bool from_external, bool flaring) {
        const float expected = SOURCE_MARKER;
        return !from_external && flaring && std::memcmp(&marker, &expected, sizeof(marker)) == 0;
    }
};
}
