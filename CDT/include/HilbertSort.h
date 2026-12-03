/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

/**
 * @file
 * Vertex insertion order: biased randomized insertion order (BRIO), random
 * rounds each 8x larger than the last, every round sorted along the Hilbert
 * curve so consecutive vertices are close. Amenta, Choi, Rote 2003.
 */

#ifndef CDT_HILBERTSORT_H
#define CDT_HILBERTSORT_H

#include "CDTUtils.h"

#include <algorithm>
#include <cstddef>
#include <vector>

namespace CDT
{
namespace detail
{

/// Hilbert curve over a 2^14 x 2^14 grid: 2 bits of curve position per level
const int gridBits = 14;
/// 32-bit sort key: BRIO round in the bits above the curve position
const int positionBits = 2 * gridBits;

/// In a square the Hilbert curve has one of 4 shapes, named by its open side.
/// Each shape visits the quadrants (x, y) in this order:
///   0 open down:  (0,0) (0,1) (1,1) (1,0)
///   1 open left:  (0,0) (1,0) (1,1) (0,1)
///   2 open right: (1,1) (0,1) (0,0) (1,0)
///   3 open up:    (1,1) (1,0) (0,0) (0,1)
/// hilbertCurve[shape][x][y] = {visit order, shape inside the quadrant}.
/// E.g. {3, 2}: in an open-down square, quadrant (1,0) is visited last and
/// the curve is open-right inside it.
struct CurveQuadrant
{
    unsigned char order, shape;
};
const CurveQuadrant hilbertCurve[4][2][2] = {
    {{{0, 1}, {1, 0}}, {{3, 2}, {2, 0}}},
    {{{0, 0}, {3, 3}}, {{1, 1}, {2, 1}}},
    {{{2, 2}, {1, 2}}, {{3, 0}, {0, 3}}},
    {{{2, 3}, {3, 1}}, {{1, 3}, {0, 2}}},
};

/// Position of grid cell (x, y) along the Hilbert curve
inline unsigned int hilbertPosition(const unsigned int x, const unsigned int y)
{
    unsigned int position = 0, shape = 0; // start open down
    for(int level = gridBits - 1; level >= 0; --level)
    {
        const CurveQuadrant& q =
            hilbertCurve[shape][x >> level & 1][y >> level & 1];
        position = position << 2 | q.order;
        shape = q.shape;
    }
    return position;
}

/// Sort key of a vertex
struct HilbertKey
{
    unsigned int key;
    VertInd vertex;
};

/// Stable radix sort by key, a byte per pass; 4 passes end in keys
inline void radixSort(HilbertKey* keys, HilbertKey* buffer, const std::size_t n)
{
    for(int shift = 0; shift < 32; shift += 8)
    {
        std::size_t start[256 + 1] = {}; // start[d]: first slot for byte d
        for(std::size_t i = 0; i < n; ++i)
            ++start[(keys[i].key >> shift & 0xFF) + 1];
        for(int byte = 0; byte < 256; ++byte)
            start[byte + 1] += start[byte];
        for(std::size_t i = 0; i < n; ++i)
            buffer[start[keys[i].key >> shift & 0xFF]++] = keys[i];
        std::swap(keys, buffer);
    }
}

/// Sort by round, then along the Hilbert curve on the vertices' bounding box
template <typename T>
void hilbertSort(
    const std::vector<V2d<T> >& vertices,
    HilbertKey* const first,
    HilbertKey* const last,
    HilbertKey* const buffer)
{
    const unsigned int maxCell = (1u << gridBits) - 1;
    const unsigned int roundMask = ~0u << positionBits;
    const std::ptrdiff_t maxCellSize = 64;
    Box2d<T> box;
    for(const HilbertKey* k = first; k != last; ++k)
        box.envelopPoint(vertices[k->vertex]);
    const T size = std::max(box.max.x - box.min.x, box.max.y - box.min.y);
    if(!(size > T(0))) // coincident vertices or NaN
        return;
    const T scale = T(maxCell) / size; // square cells
    for(HilbertKey* k = first; k != last; ++k)
    {
        const V2d<T>& v = vertices[k->vertex];
        k->key = (k->key & roundMask) |
                 hilbertPosition(
                     static_cast<unsigned int>((v.x - box.min.x) * scale),
                     static_cast<unsigned int>((v.y - box.min.y) * scale));
    }
    radixSort(first, buffer, last - first);
    // equal keys share a round and a grid cell: refine crowded cells
    for(HilbertKey* cell = first; cell != last;)
    {
        HilbertKey* cellEnd = cell + 1;
        while(cellEnd != last && cellEnd->key == cell->key)
            ++cellEnd;
        if(cellEnd - cell > maxCellSize)
            hilbertSort(vertices, cell, cellEnd, buffer);
        cell = cellEnd;
    }
}

/// Insertion order of vertices [first, end)
template <typename T>
std::vector<VertInd>
hilbertBRIOOrder(const std::vector<V2d<T> >& vertices, const VertInd first)
{
    const unsigned int maxRound = ~0u >> positionBits;
    const int roundGrowthLog2 = 3; // rounds grow 2^3 = 8x
    const unsigned int roundDigitMask = (1u << roundGrowthLog2) - 1;
    const std::size_t minFirstRound = 64;
    const std::size_t n = vertices.size() - first;
    unsigned int lastRound = 0;
    while(lastRound < maxRound &&
          n >> roundGrowthLog2 * (lastRound + 1) >= minFirstRound)
        ++lastRound;
    std::vector<HilbertKey> keys(n), buffer(n);
    for(std::size_t i = 0; i < n; ++i)
    {
        // each zero digit (chance 1/8) moves the vertex a round earlier
        SplitMix64RandGen::uint64 bits = SplitMix64RandGen(i)();
        unsigned int round = lastRound;
        for(; round > 0 && !(bits & roundDigitMask); bits >>= roundGrowthLog2)
            --round;
        const HilbertKey key = {round << positionBits, VertInd(first + i)};
        keys[i] = key;
    }
    if(n)
        hilbertSort(vertices, &keys[0], &keys[0] + n, &buffer[0]);
    std::vector<VertInd> order(n);
    for(std::size_t i = 0; i < n; ++i)
        order[i] = keys[i].vertex;
    return order;
}

} // namespace detail
} // namespace CDT

#endif // CDT_HILBERTSORT_H
