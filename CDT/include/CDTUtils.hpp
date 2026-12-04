/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

/**
 * @file
 * Utilities and helpers - implementation
 */
#ifndef CDT_zWlHcbQZQyBBqPgxvFDT
#define CDT_zWlHcbQZQyBBqPgxvFDT

#include "CDTUtils.h"

#include "predicates.h" // robust predicates: orient, in-circle

#include <stdexcept>

CDT_ENSURE_PRECISE_MATH_FOR_CONSTRUCTIONS

namespace CDT
{

CDT_INLINE_IF_HEADER_ONLY Index ccw(Index i)
{
    return Index((i + 1) % 3);
}

CDT_INLINE_IF_HEADER_ONLY Index cw(Index i)
{
    return Index((i + 2) % 3);
}

CDT_INLINE_IF_HEADER_ONLY bool isOnEdge(const PtTriLocation::Enum location)
{
    return location == PtTriLocation::OnEdge1 ||
           location == PtTriLocation::OnEdge2 ||
           location == PtTriLocation::OnEdge3;
}

CDT_INLINE_IF_HEADER_ONLY Index edgeNeighbor(const PtTriLocation::Enum location)
{
    assert(isOnEdge(location));
    return static_cast<Index>(location - PtTriLocation::OnEdge1);
}

template <typename T>
T orient2D(const V2d<T>& p, const V2d<T>& v1, const V2d<T>& v2)
{
    return predicates::orient2d(v1.x, v1.y, v2.x, v2.y, p.x, p.y);
}

template <typename T>
PtLineLocation::Enum locatePointLine(
    const V2d<T>& p,
    const V2d<T>& v1,
    const V2d<T>& v2,
    const T orientationTolerance)
{
    return classifyOrientation(orient2D(p, v1, v2), orientationTolerance);
}

template <typename T>
PtLineLocation::Enum
classifyOrientation(const T orientation, const T orientationTolerance)
{
    if(orientation < -orientationTolerance)
        return PtLineLocation::Right;
    if(orientation > orientationTolerance)
        return PtLineLocation::Left;
    return PtLineLocation::OnLine;
}

template <typename T>
PtTriLocation::Enum locatePointTriangle(
    const V2d<T>& p,
    const V2d<T>& v1,
    const V2d<T>& v2,
    const V2d<T>& v3)
{
    PtTriLocation::Enum result = PtTriLocation::Inside;
    PtLineLocation::Enum edgeCheck = locatePointLine(p, v1, v2);
    if(edgeCheck == PtLineLocation::Right)
        return PtTriLocation::Outside;
    if(edgeCheck == PtLineLocation::OnLine)
        result = PtTriLocation::OnEdge1;
    edgeCheck = locatePointLine(p, v2, v3);
    if(edgeCheck == PtLineLocation::Right)
        return PtTriLocation::Outside;
    if(edgeCheck == PtLineLocation::OnLine)
    {
        result = (result == PtTriLocation::Inside) ? PtTriLocation::OnEdge2
                                                   : PtTriLocation::OnVertex;
    }
    edgeCheck = locatePointLine(p, v3, v1);
    if(edgeCheck == PtLineLocation::Right)
        return PtTriLocation::Outside;
    if(edgeCheck == PtLineLocation::OnLine)
    {
        result = (result == PtTriLocation::Inside) ? PtTriLocation::OnEdge3
                                                   : PtTriLocation::OnVertex;
    }
    return result;
}

CDT_INLINE_IF_HEADER_ONLY Index opoNbr(const Index vertIndex)
{
    if(vertIndex == Index(0))
        return Index(1);
    if(vertIndex == Index(1))
        return Index(2);
    if(vertIndex == Index(2))
        return Index(0);
    assert(false && "Invalid vertex index");
    handleException(std::runtime_error("Invalid vertex index"));
    return invalidIndex;
}

CDT_INLINE_IF_HEADER_ONLY Index opoVrt(const Index neighborIndex)
{
    if(neighborIndex == Index(0))
        return Index(2);
    if(neighborIndex == Index(1))
        return Index(0);
    if(neighborIndex == Index(2))
        return Index(1);
    assert(false && "Invalid neighbor index");
    handleException(std::runtime_error("Invalid neighbor index"));
    return invalidIndex;
}

template <typename T>
bool isInCircumcircle(
    const V2d<T>& p,
    const V2d<T>& v1,
    const V2d<T>& v2,
    const V2d<T>& v3)
{
    return predicates::incircle(v1.x, v1.y, v2.x, v2.y, v3.x, v3.y, p.x, p.y) >
           T(0);
}

CDT_INLINE_IF_HEADER_ONLY
bool verticesShareEdge(const TriIndVec& aTris, const TriIndVec& bTris)
{
    for(TriIndVec::const_iterator it = aTris.begin(); it != aTris.end(); ++it)
        if(std::find(bTris.begin(), bTris.end(), *it) != bTris.end())
            return true;
    return false;
}

template <typename T>
T distanceSquared(const T ax, const T ay, const T bx, const T by)
{
    const T dx = bx - ax;
    const T dy = by - ay;
    return dx * dx + dy * dy;
}

template <typename T>
T distance(const T ax, const T ay, const T bx, const T by)
{
    return std::sqrt(distanceSquared(ax, ay, bx, by));
}

template <typename T>
T distance(const V2d<T>& a, const V2d<T>& b)
{
    return distance(a.x, a.y, b.x, b.y);
}

template <typename T>
T distanceSquared(const V2d<T>& a, const V2d<T>& b)
{
    return distanceSquared(a.x, a.y, b.x, b.y);
}

bool touchesSuperTriangle(const Triangle& t)
{
    return t.vertices[0] < nSuperTriVerts || t.vertices[1] < nSuperTriVerts ||
           t.vertices[2] < nSuperTriVerts;
}

namespace detail
{

template <typename T>
bool isEncroachingOnEdge(
    const V2d<T>& v,
    const V2d<T>& edgeStart,
    const V2d<T>& edgeEnd)
{
    // strictly inside the edge's diametral circle: the angle at v is obtuse
    return predicates::indiamcircle(
               edgeStart.x, edgeStart.y, edgeEnd.x, edgeEnd.y, v.x, v.y) >
           T(0);
}

template <typename T>
T doubledArea(const V2d<T>& a, const V2d<T>& b, const V2d<T>& c)
{
    return std::abs(orient2D(a, b, c));
}

template <typename T>
T sineOfSmallestAngle(const V2d<T>& a, const V2d<T>& b, const V2d<T>& c)
{
    // find sides of the smallest angle using law of sines:
    T sideA = distance(a, b), sideB = distance(b, c);
    if(sideA > sideB)
        std::swap(sideA, sideB);
    sideA = std::max(sideA, distance(a, c));
    return (doubledArea(a, b, c) / sideA) / sideB;
}

} // namespace detail

template <typename T>
T area(const V2d<T>& a, const V2d<T>& b, const V2d<T>& c)
{
    return detail::doubledArea(a, b, c) / T(2);
}

template <typename T>
V2d<T> circumcenter(V2d<T> a, V2d<T> b, V2d<T> c)
{
    const T denom = T(2) * orient2D(a, b, c);
    assert(denom != T(0));
    const T aLenSq = distanceSquared(a, c), bLenSq = distanceSquared(b, c);
    a.x -= c.x, a.y -= c.y;
    b.x -= c.x, b.y -= c.y;
    c.x += (b.y * aLenSq - a.y * bLenSq) / denom;
    c.y += (a.x * bLenSq - b.x * aLenSq) / denom;
    return c;
}

template <typename T>
T smallestAngle(const V2d<T>& a, const V2d<T>& b, const V2d<T>& c)
{
    const T angleSine = detail::sineOfSmallestAngle(a, b, c);
    assert(angleSine >= -1 && angleSine <= 1);
    return std::asin(angleSine);
}

template <typename T>
T degToRad(const T degrees)
{
    return degrees / T(180) * T(CDT_M_PI);
}

} // namespace CDT

CDT_RESTORE_MATH_SETTINGS_FOR_CONSTRUCTIONS

#endif // header-guard
