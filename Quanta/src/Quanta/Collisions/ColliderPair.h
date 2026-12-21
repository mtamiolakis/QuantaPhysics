#pragma once

#include <Quanta/Handles/ColliderHandle.h>
#include <cstdint>
#include <utility>

namespace Quanta
{
    // Two colliders, lower handle first: the same pair always has the same order.
    struct ColliderPair
    {
    private:
        friend struct EventLayout;	// The C API's layout checks
        ColliderHandle first;
        ColliderHandle second;

    public:
        ColliderPair() = default;

        ColliderPair(ColliderHandle a, ColliderHandle b)
            : first(a < b ? a : b), second(a < b ? b : a)
        {}

        ColliderHandle First() const { return first; }
        ColliderHandle Second() const { return second; }

        // The other collider of the pair, given one of them.
        ColliderHandle Other(ColliderHandle self) const { return first == self ? second : first; }

        bool operator==(const ColliderPair& other) const { return first == other.first && second == other.second; }
        bool operator!=(const ColliderPair& other) const { return !(*this == other); }

        struct Hash
        {
            size_t operator()(const ColliderPair& pair) const noexcept
            {
                const uint64_t key = ((uint64_t)(uint32_t)(int)pair.first << 32) | (uint64_t)(uint32_t)(int)pair.second;
                return std::hash<uint64_t>()(key);
            }
        };
    };
}