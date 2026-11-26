/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

/**
 * @file
 * Explicit template instantiations for `float` and `double` coordinate types.
 *
 * Explicit instantiations are used when consuming as a compiled library.
 * In almost all of the cases 'float' and 'double' are sufficient.
 * Feel free to extend this with custom data types if needed.
 */

#ifdef CDT_USE_AS_COMPILED_LIBRARY

#include "CDT.hpp"
#include "CDTUtils.hpp"
#include "Triangulation.hpp"
#include "VerifyTopology.h"

namespace CDT
{

template struct CDT_EXPORT V2d<float>;
template struct CDT_EXPORT V2d<double>;

template struct CDT_EXPORT Box2d<float>;
template struct CDT_EXPORT Box2d<double>;

template class CDT_EXPORT Triangulation<float>;
template class CDT_EXPORT Triangulation<double>;

template CDT_EXPORT Unrefined Triangulation<float>::refineTriangles<
    FifoQueue<tuple<float, TriInd, VerticesArr3> > >(
    VertInd,
    RefinementCriterion::Enum,
    float,
    std::vector<bool>*,
    float);
template CDT_EXPORT Unrefined Triangulation<double>::refineTriangles<
    FifoQueue<tuple<double, TriInd, VerticesArr3> > >(
    VertInd,
    RefinementCriterion::Enum,
    double,
    std::vector<bool>*,
    double);
template CDT_EXPORT Unrefined Triangulation<float>::refineTriangles<
    std::priority_queue<tuple<float, TriInd, VerticesArr3> > >(
    VertInd,
    RefinementCriterion::Enum,
    float,
    std::vector<bool>*,
    float);
template CDT_EXPORT Unrefined Triangulation<double>::refineTriangles<
    std::priority_queue<tuple<double, TriInd, VerticesArr3> > >(
    VertInd,
    RefinementCriterion::Enum,
    double,
    std::vector<bool>*,
    double);

template CDT_EXPORT DuplicatesInfo
RemoveDuplicates<float>(std::vector<V2d<float> >&);
template CDT_EXPORT DuplicatesInfo
RemoveDuplicates<double>(std::vector<V2d<double> >&);

template CDT_EXPORT DuplicatesInfo RemoveDuplicatesAndRemapEdges<float>(
    std::vector<V2d<float> >&,
    std::vector<Edge>&);
template CDT_EXPORT DuplicatesInfo RemoveDuplicatesAndRemapEdges<double>(
    std::vector<V2d<double> >&,
    std::vector<Edge>&);

template CDT_EXPORT float degToRad<float>(float);
template CDT_EXPORT double degToRad<double>(double);

template CDT_EXPORT float
orient2D<float>(const V2d<float>&, const V2d<float>&, const V2d<float>&);
template CDT_EXPORT double
orient2D<double>(const V2d<double>&, const V2d<double>&, const V2d<double>&);

template CDT_EXPORT float
area<float>(const V2d<float>&, const V2d<float>&, const V2d<float>&);
template CDT_EXPORT double
area<double>(const V2d<double>&, const V2d<double>&, const V2d<double>&);

template CDT_EXPORT V2d<float>
circumcenter<float>(V2d<float>, V2d<float>, V2d<float>);
template CDT_EXPORT V2d<double>
circumcenter<double>(V2d<double>, V2d<double>, V2d<double>);

template CDT_EXPORT float
smallestAngle<float>(const V2d<float>&, const V2d<float>&, const V2d<float>&);
template CDT_EXPORT double smallestAngle<double>(
    const V2d<double>&,
    const V2d<double>&,
    const V2d<double>&);

template CDT_EXPORT bool
verifyTopology<float>(const CDT::Triangulation<float>&);
template CDT_EXPORT bool
verifyTopology<double>(const CDT::Triangulation<double>&);

template CDT_EXPORT bool verifyWinding<float>(const CDT::Triangulation<float>&);
template CDT_EXPORT bool
verifyWinding<double>(const CDT::Triangulation<double>&);

template CDT_EXPORT float distance(const V2d<float>& a, const V2d<float>& b);
template CDT_EXPORT double distance(const V2d<double>& a, const V2d<double>& b);

template CDT_EXPORT float
distanceSquared(const V2d<float>& a, const V2d<float>& b);
template CDT_EXPORT double
distanceSquared(const V2d<double>& a, const V2d<double>& b);

} // namespace CDT

#endif
