/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

/**
 * @file
 * Triangulation class
 */

#ifndef CDT_vW1vZ0lO8rS4gY4uI4fB
#define CDT_vW1vZ0lO8rS4gY4uI4fB

#include "CDTUtils.h"

#include <algorithm>
#include <cstdlib>
#include <iterator>
#include <stack>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

/// Namespace containing triangulation functionality
namespace CDT
{

/// @addtogroup API
/// @{

/**
 * Enum of strategies for treating intersecting constraint edges
 */
struct CDT_EXPORT IntersectingConstraintEdges
{
    /**
     * The Enum itself
     * @note needed to pre c++11 compilers that don't support 'class enum'
     */
    enum Enum
    {
        NotAllowed, ///< constraint edge intersections are not allowed
        TryResolve, ///< attempt to resolve constraint edge intersections
    };
};

/**
 * Enum of strategies for triangles refinement
 */
struct CDT_EXPORT RefinementCriterion
{
    /**
     * The Enum itself
     * @note needed to pre c++11 compilers that don't support 'class enum'
     */
    enum Enum
    {
        SmallestAngle, ///< constraint minimum triangles angle
        LargestArea,   ///< constraint maximum triangles area
    };
};

/**
 * Enum of bad triangles refinement orders
 */
struct CDT_EXPORT RefinementOrder
{
    /**
     * The Enum itself
     * @note needed to pre c++11 compilers that don't support 'class enum'
     */
    enum Enum
    {
        FIFO,       ///< in the order found
        WorstFirst, ///< worst first
    };
};

/// FIFO queue with `top()` like `std::priority_queue`
template <typename T>
struct FifoQueue : std::queue<T>
{
    const T& top() const
    {
        return this->front();
    }
};

/**
 * Counts of the refinements that Triangulation::refineTriangles was not able
 * to perform
 * @note a triangle or an edge is counted once per attempt to refine it and is
 * re-visited after nearby splits: the same triangle or edge can be counted
 * more than once
 * @note to locate the problems in the resulting triangulation use
 * Triangulation::findUnrefinedTriangles and
 * Triangulation::findEncroachedFixedEdges
 */
struct CDT_EXPORT Unrefined
{
    /// triangles whose shortest edge is shorter than the threshold
    std::size_t shortEdgeTriangles;
    /// triangles whose circumcenter is outside the triangulated area
    std::size_t circumcenterOutside;
    /// triangles whose circumcenter coincides with an existing vertex
    std::size_t circumcenterOnVertex;
    /// triangles whose smallest angle is enclosed by two fixed edges: such an
    /// angle comes from the input and can not be made any larger
    std::size_t sharpFixedCorner;
    /// fixed edges that are shorter than the threshold
    std::size_t shortEdges;
    /// fixed edges whose split vertex can not be placed: inserting it would
    /// break the triangulation's topology
    /// @note in practice one of the edge's triangles is thinner than an ulp
    std::size_t splitVertexInvalid;

    /// Constructor: all the counts start at zero
    Unrefined();
};

/**
 * Type used for storing layer depths for triangles
 * @note LayerDepth should support 60K+ layers, which could be to much or
 * too little for some use cases. Feel free to re-define this typedef.
 */
typedef unsigned short LayerDepth;
typedef LayerDepth BoundaryOverlapCount;

/**
 * Contains source location info: file, function, line
 */
class SourceLocation
{
public:
    /// Constructor
    SourceLocation(const std::string& file, const std::string& func, int line)
        : m_file(file)
        , m_func(func)
        , m_line(line)
    {}
    /// source file
    const std::string& file() const
    {
        return m_file;
    }
    /// source function
    const std::string& func() const
    {
        return m_func;
    }
    /// source line
    int line() const
    {
        return m_line;
    }

private:
    std::string m_file;
    std::string m_func;
    int m_line;
};

/// Macro for getting source location
#define CDT_SOURCE_LOCATION                                                    \
    SourceLocation(std::string(__FILE__), std::string(__func__), __LINE__)

/**
 * Base class for errors. Contains error description and source location: file,
 * function, line
 */
class CDT_EXPORT Error : public std::runtime_error
{
public:
    /// Constructor
    Error(const std::string& description, const SourceLocation& srcLoc)
        : std::runtime_error(
              description + "\nin '" + srcLoc.func() + "' at " + srcLoc.file() +
              ":" + CDT::to_string(srcLoc.line()))
        , m_description(description)
        , m_srcLoc(srcLoc)
    {}
    /// Destructor
    virtual ~Error() CDT_NOEXCEPT
    {}
    /// Get error description
    const std::string& description() const
    {
        return m_description;
    }
    /// Get source location from where the error was thrown
    const SourceLocation& sourceLocation() const
    {
        return m_srcLoc;
    }

private:
    std::string m_description;
    SourceLocation m_srcLoc;
};

/**
 * Error thrown when triangulation modification is attempted after it was
 * finalized
 */
class CDT_EXPORT FinalizedError : public Error
{
public:
    /// Constructor
    FinalizedError(const SourceLocation& srcLoc)
        : Error(
              "Triangulation was finalized with 'erase...' method. Further "
              "modification is not possible.",
              srcLoc)
    {}
};

/**
 * Error thrown when duplicate vertex is detected during vertex insertion
 */
class CDT_EXPORT DuplicateVertexError : public Error
{
public:
    /// Constructor
    DuplicateVertexError(
        const VertInd v1,
        const VertInd v2,
        const SourceLocation& srcLoc)
        : Error(
              "Duplicate vertex detected: #" + CDT::to_string(v1) +
                  " is a duplicate of #" + CDT::to_string(v2),
              srcLoc)
        , m_v1(v1)
        , m_v2(v2)
    {}
    /// first duplicate
    VertInd v1() const
    {
        return m_v1;
    }
    /// second duplicate
    VertInd v2() const
    {
        return m_v2;
    }

private:
    VertInd m_v1, m_v2;
};

/**
 * Error thrown when intersecting constraint edges are detected, but
 * triangulation is not configured to attempt to resolve them
 */
class CDT_EXPORT IntersectingConstraintsError : public Error
{
public:
    /// Constructor
    IntersectingConstraintsError(
        const Edge& e1,
        const Edge& e2,
        const SourceLocation& srcLoc)
        : Error(
              "Intersecting constraint edges detected: (" +
                  CDT::to_string(e1.v1()) + ", " + CDT::to_string(e1.v2()) +
                  ") intersects (" + CDT::to_string(e2.v1()) + ", " +
                  CDT::to_string(e2.v2()) + ")",
              srcLoc)
        , m_e1(e1)
        , m_e2(e2)
    {}
    /// first intersecting constraint
    const Edge& e1() const
    {
        return m_e1;
    }
    /// second intersecting constraint
    const Edge& e2() const
    {
        return m_e2;
    }

private:
    Edge m_e1, m_e2;
};

/**
 * Error thrown when resolving intersecting constraints fails: floating-point
 * rounding places the computed split vertex outside the edge's adjacent
 * triangles, so it can not be inserted
 */
class CDT_EXPORT InvalidEdgeSplitVertex : public Error
{
public:
    /// Constructor
    InvalidEdgeSplitVertex(
        const Edge& e1,
        const Edge& e2,
        const SourceLocation& srcLoc)
        : Error(
              "Intersection of constraint edges (" + CDT::to_string(e1.v1()) +
                  ", " + CDT::to_string(e1.v2()) + ") and (" +
                  CDT::to_string(e2.v1()) + ", " + CDT::to_string(e2.v2()) +
                  ") can not be resolved: computed split vertex is invalid",
              srcLoc)
        , m_e1(e1)
        , m_e2(e2)
    {}
    /// first intersecting constraint
    const Edge& e1() const
    {
        return m_e1;
    }
    /// second intersecting constraint
    const Edge& e2() const
    {
        return m_e2;
    }

private:
    Edge m_e1, m_e2;
};

class CDT_EXPORT AccessingInvalidIndex : public Error
{
public:
    AccessingInvalidIndex(const SourceLocation& srcLoc)
        : Error("Accessing invalid index", srcLoc)
    {}
};

template <typename TIndex>
class CDT_EXPORT OptionalIndex
{
public:
    OptionalIndex(const TIndex index)
        : m_index(index)
    {}
    bool hasValue() const
    {
        return m_index != TIndex(invalidIndexSizeType);
    }
    TIndex value() const
    {
        if(!hasValue())
            handleException(AccessingInvalidIndex(CDT_SOURCE_LOCATION));
        return m_index;
    }

private:
    TIndex m_index;
};

typedef OptionalIndex<VertInd> OptionalVertInd; ///< Optional vertex index
typedef OptionalIndex<TriInd> OptionalTriInd;   ///< Optional triangle index

/**
 * What type of vertex is added to the triangulation
 */
struct CDT_EXPORT AddVertexType
{
    /**
     * The Enum itself
     * @note needed to pre c++11 compilers that don't support 'class enum'
     */
    enum Enum
    {
        /// Original vertex from user input
        UserInput,
        /// During conforming triangulation edge mid-point is added
        FixedEdgeMidpoint,
        /// Resolving fixed/constraint edges' intersection
        FixedEdgesIntersection,
        /// Refinement: circumcenter of a poor-quality triangle
        RefinementCircumcenter,
        /// Refinement: split of an encroached fixed edge
        RefinementEdgeSplit,
    };
};

#ifdef CDT_ENABLE_CALLBACK_HANDLER

/**
 * What type of triangle change happened
 */
struct CDT_EXPORT TriangleChangeType
{
    /**
     * The Enum itself
     * @note needed to pre c++11 compilers that don't support 'class enum'
     */
    enum Enum
    {
        AddedNew,         ///< new triangle added to the triangulation
        ModifiedExisting, ///< existing triangle was modified
    };
};

// parameter names are used for documentation purposes, even if they are un-used
// in the interface's default implementation
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"

/**
 * Interface for the callback handler that user can derive from and inject into
 * the triangulation to monitor certain events or order aborting the calculation
 */
class CDT_EXPORT ICallbackHandler
{
public:
    /// Virtual destructor
    virtual ~ICallbackHandler()
    {}

    /**
     *  Called when super-triangle is added.
     * 1.Added three new vertices with indices 0, 1, 2
     * 2. Added one a new triangle with an index 0
     */
    virtual void onAddSuperTriangle()
    {}

    /**
     * Called when inserted vertex is inside a triangle.
     * The triangle is split in three: original trianlge is re-purposed and two
     * new triangles are added
     * @param iRepurposedTri index of original triangle containing the point
     * that will be modified (re-purposed)
     * @param iNewTri1 index of first added new triangle
     * @param iNewTri2 index of second added new triangle
     */
    virtual void onInsertVertexInsideTriangle(
        const TriInd iRepurposedTri,
        const TriInd iNewTri1,
        const TriInd iNewTri2)
    {}

    /**
     * Called when inserted vertex is on an edge.
     * Two triangles sharing an edge are split in four:original triangles are
     * re-purposed and two new triangles are added.
     * @param iRepurposedTri1 index of first original triangle sharing an edge
     * that will be modified (re-purposed)
     * @param iRepurposedTri2 index of second original triangle sharing
     * an edge that will be modified (re-purposed)
     * @param iNewTri1 index of first added new triangle
     * @param iNewTri2 index of second added new triangle
     */
    virtual void onInsertVertexOnEdge(
        const TriInd iRepurposedTri1,
        const TriInd iRepurposedTri2,
        const TriInd iNewTri1,
        const TriInd iNewTri2)
    {}

    /**
     * Called just before an edge between tro triangles is flipped
     * @param iT index of the first triangle sharing an edge
     * @param iTopo index of the second triangle sharing an edge
     */
    virtual void onFlipEdge(const TriInd iT, const TriInd iTopo)
    {}

    /**
     * Called at the start of adding new vertex to the triangulation
     * @param iV index of the vertex
     * @param vertexType what type of vertex is being added
     */
    virtual void
    onAddVertexStart(const VertInd iV, const AddVertexType::Enum vertexType)
    {}

    /**
     * Called at the start of adding a constraint edge to the triangulation
     * @param edge constraint that is added/enforced
     */
    virtual void onAddEdgeStart(const Edge& edge)
    {}

    /**
     * Called when inserting a constraint edge causes polygon containing
     * triangles to be re-triangulated
     * @tris triangles in the polygon that will be re-triangulated and triangles
     * re-purposed
     */
    virtual void onReTriangulatePolygon(const std::vector<TriInd>& tris)
    {}

    /**
     * Tells whether the user wants to abort the triangulation at the earliest
     * opportunity
     */
    virtual bool isAbortCalculation() const
    {
        return false;
    };
};

// parameter names are used for documentation purposes, even if they are
// un-used in the interface's default implementation
#pragma GCC diagnostic pop

#endif

/**
 * @defgroup Triangulation Triangulation Class
 * Class performing triangulations.
 */
/// @{

/**
 * Data structure representing a 2D constrained Delaunay triangulation
 *
 * @tparam T type of vertex coordinates (e.g., float, double)
 */
template <typename T>
class CDT_EXPORT Triangulation
{
public:
    typedef std::vector<V2d<T> > V2dVec; ///< Vertices vector
    V2dVec vertices;                     ///< triangulation's vertices
    TriangleVec triangles;               ///< triangulation's triangles

    /** Stores count of overlapping boundaries for a fixed edge. If no entry is
     * present for an edge: no boundaries overlap.
     * @note map only has entries for fixed for edges that represent overlapping
     * boundaries
     * @note needed for handling depth calculations and hole-removel in case of
     * overlapping boundaries
     */
    unordered_map<Edge, BoundaryOverlapCount> overlapCount;

    /** Stores list of original edges represented by a given fixed edge
     * @note map only has entries for edges where multiple original fixed edges
     * overlap or where a fixed edge is a part of original edge created by
     * conforming Delaunay triangulation vertex insertion
     */
    unordered_map<Edge, EdgeVec> pieceToOriginals;

    /*____ API _____*/
    /// Default constructor
    Triangulation();
    /**
     * Constructor
     * @param intersectingEdgesStrategy strategy for treating intersecting
     * constraint edges
     * @param minDistToConstraintEdge distance within which point is considered
     * to be lying on a constraint edge. Used when adding constraints to the
     * triangulation.
     */
    Triangulation(
        IntersectingConstraintEdges::Enum intersectingEdgesStrategy,
        T minDistToConstraintEdge);
    /**
     * Insert custom point-types specified by iterator range and X/Y-getters
     * @tparam TVertexIter iterator that dereferences to custom point type
     * @tparam TGetVertexCoordX function object getting x coordinate from
     * vertex. Getter signature: const TVertexIter::value_type& -> T
     * @tparam TGetVertexCoordY function object getting y coordinate from
     * vertex. Getter signature: const TVertexIter::value_type& -> T
     * @param first beginning of the range of vertices to add
     * @param last end of the range of vertices to add
     * @param getX getter of X-coordinate
     * @param getY getter of Y-coordinate
     * @throw FinalizedError if triangulation was already finalized
     * @throw DuplicateVertexError if an inserted vertex is a duplicate
     * @throw Error if, in a repeated call, a vertex is not strictly inside the
     * super-triangle created by the first call. No vertices are added then.
     */
    template <
        typename TVertexIter,
        typename TGetVertexCoordX,
        typename TGetVertexCoordY>
    void insertVertices(
        TVertexIter first,
        TVertexIter last,
        TGetVertexCoordX getX,
        TGetVertexCoordY getY);
    /**
     * Insert vertices into triangulation
     * @param vertices vector of vertices to insert
     * @throw FinalizedError if triangulation was already finalized
     * @throw DuplicateVertexError if an inserted vertex is a duplicate
     * @throw Error if, in a repeated call, a vertex is not strictly inside the
     * super-triangle created by the first call. No vertices are added then.
     */
    void insertVertices(const std::vector<V2d<T> >& vertices);
    /**
     * Insert constraint edges into triangulation for <b>Constrained Delaunay
     * Triangulation</b> (for example see figure below).
     *
     * Uses only original vertices: no new verties are added
     *
     * <img src="./images/show-case.png" alt="CDT show-case: constrained and
     * conforming triangulations, convex hulls, automatically removing holes"
     * style='height: 100%; width: 100%; max-height: 300px; object-fit:
     * contain'/>
     *
     * @note Each fixed edge is inserted by deleting the triangles it crosses,
     * followed by the triangulation of the polygons on each side of the edge.
     * <b> No new vertices are inserted.</b>
     * @note If some edge appears more than once in the input this means that
     * multiple boundaries overlap at the edge and impacts how hole detection
     * algorithm of Triangulation::eraseOuterTrianglesAndHoles works.
     * <b>Make sure there are no erroneous duplicates.</b>
     * @tparam TEdgeIter iterator that dereferences to custom edge type
     * @tparam TGetEdgeVertexStart function object getting start vertex index
     * from an edge.
     * Getter signature: const TEdgeIter::value_type& -> CDT::VertInd
     * @tparam TGetEdgeVertexEnd function object getting end vertex index from
     * an edge. Getter signature: const TEdgeIter::value_type& -> CDT::VertInd
     * @param first beginning of the range of edges to add
     * @param last end of the range of edges to add
     * @param getStart getter of edge start vertex index
     * @param getEnd getter of edge end vertex index
     * @throw FinalizedError if triangulation was already finalized
     * @throw IntersectingConstraintsError if edges intersect and intersecting
     * constraint edges are not allowed
     * @throw InvalidEdgeSplitVertex if an edges intersection position breaks
     * triangulation topology due to floating-point rounding
     */
    template <
        typename TEdgeIter,
        typename TGetEdgeVertexStart,
        typename TGetEdgeVertexEnd>
    void insertEdges(
        TEdgeIter first,
        TEdgeIter last,
        TGetEdgeVertexStart getStart,
        TGetEdgeVertexEnd getEnd);
    /**
     * Insert constraint edges into triangulation for <b>Constrained Delaunay
     * Triangulation</b> (for example see figure below).
     *
     * Uses only original vertices: no new verties are added
     *
     * <img src="./images/show-case.png" alt="CDT show-case: constrained and
     * conforming triangulations, convex hulls, automatically removing holes"
     * style='height: 100%; width: 100%; max-height: 300px; object-fit:
     * contain'/>
     *
     * @note Each fixed edge is inserted by deleting the triangles it crosses,
     * followed by the triangulation of the polygons on each side of the edge.
     * <b> No new vertices are inserted.</b>
     * @note If some edge appears more than once in the input this means that
     * multiple boundaries overlap at the edge and impacts how hole detection
     * algorithm of Triangulation::eraseOuterTrianglesAndHoles works.
     * <b>Make sure there are no erroneous duplicates.</b>
     * @tparam edges constraint edges
     * @throw FinalizedError if triangulation was already finalized
     * @throw IntersectingConstraintsError if edges intersect and intersecting
     * constraint edges are not allowed
     * @throw InvalidEdgeSplitVertex if an edges intersection position breaks
     * triangulation topology due to floating-point rounding
     */
    void insertEdges(const std::vector<Edge>& edges);
    /**
     * Insert constraint edges into triangulation for <b>Conforming Delaunay
     * Triangulation</b> (for example see figure below).
     *
     * May add new vertices.
     *
     * <img src="./images/show-case.png" alt="CDT show-case: constrained and
     * conforming triangulations, convex hulls, automatically removing holes"
     * style='height: 100%; width: 100%; max-height: 300px; object-fit:
     * contain'/>
     *
     * @note For each fixed edge that is not present in the triangulation its
     * midpoint is recursively added until the original edge is represented by a
     * sequence of its pieces. <b> New vertices are inserted.</b>
     * @note If some edge appears more than once the input this
     * means that multiple boundaries overlap at the edge and impacts how hole
     * detection algorithm of Triangulation::eraseOuterTrianglesAndHoles works.
     * <b>Make sure there are no erroneous duplicates.</b>
     * @tparam TEdgeIter iterator that dereferences to custom edge type
     * @tparam TGetEdgeVertexStart function object getting start vertex index
     * from an edge.
     * Getter signature: const TEdgeIter::value_type& -> CDT::VertInd
     * @tparam TGetEdgeVertexEnd function object getting end vertex index from
     * an edge. Getter signature: const TEdgeIter::value_type& -> CDT::VertInd
     * @param first beginning of the range of edges to add
     * @param last end of the range of edges to add
     * @param getStart getter of edge start vertex index
     * @param getEnd getter of edge end vertex index
     * @throw FinalizedError if triangulation was already finalized
     * @throw IntersectingConstraintsError if edges intersect and intersecting
     * constraint edges are not allowed
     * @throw InvalidEdgeSplitVertex if an edges intersection position breaks
     * triangulation topology due to floating-point rounding
     */
    template <
        typename TEdgeIter,
        typename TGetEdgeVertexStart,
        typename TGetEdgeVertexEnd>
    void conformToEdges(
        TEdgeIter first,
        TEdgeIter last,
        TGetEdgeVertexStart getStart,
        TGetEdgeVertexEnd getEnd);
    /**
     * Insert constraint edges into triangulation for <b>Conforming Delaunay
     * Triangulation</b> (for example see figure below).
     *
     * May add new vertices.
     *
     * <img src="./images/show-case.png" alt="CDT show-case: constrained and
     * conforming triangulations, convex hulls, automatically removing holes"
     * style='height: 100%; width: 100%; max-height: 300px; object-fit:
     * contain'/>
     *
     * @note For each fixed edge that is not present in the triangulation its
     * midpoint is recursively added until the original edge is represented by a
     * sequence of its pieces. <b> New vertices are inserted.</b>
     * @note If some edge appears more than once the input this
     * means that multiple boundaries overlap at the edge and impacts how hole
     * detection algorithm of Triangulation::eraseOuterTrianglesAndHoles works.
     * <b>Make sure there are no erroneous duplicates.</b>
     * @tparam edges edges to conform to
     * @throw FinalizedError if triangulation was already finalized
     * @throw IntersectingConstraintsError if edges intersect and intersecting
     * constraint edges are not allowed
     * @throw InvalidEdgeSplitVertex if an edges intersection position breaks
     * triangulation topology due to floating-point rounding
     */
    void conformToEdges(const std::vector<Edge>& edges);
    /**
     * Triangles refinement by splitting bad triangles
     * @note bad triangles don't fulfill constraints defined by the user
     * @param maxVerticesToInsert budget of Steiner vertices to insert
     * @param refinementCriterion refinement strategy that is used to identify
     * bad triangles
     * @param refinementThreshold threshold value for refinement
     * @param toEraseOrNull if not null, triangles marked in this mask are
     * skipped as refinement candidates and triangles replacing them are marked.
     * Flag `i` is for triangle `i`; triangles without a flag are kept, so an
     * empty mask marks nothing. It is resized to a flag for each triangle.
     * Usually comes from a `collectXXX` method; caller then passes it to
     * #finalizeTriangulation.
     * @param minEdgeLength don't split edges/triangles already this short:
     * acute corners and close fixed edges can otherwise force ever-shrinking
     * splits. 0 never gives up.
     * @param refinementOrder bad triangles refinement order
     * @return refinements that could not be performed
     * @throw FinalizedError if triangulation was already finalized
     */
    Unrefined refineTriangles(
        VertInd maxVerticesToInsert,
        RefinementCriterion::Enum refinementCriterion =
            RefinementCriterion::SmallestAngle,
        T refinementThreshold = degToRad(T(20)),
        std::vector<bool>* toEraseOrNull = NULL,
        T minEdgeLength = T(1e-6),
        RefinementOrder::Enum refinementOrder = RefinementOrder::FIFO);
    /**
     * #refineTriangles with a custom queue of bad triangles
     * @tparam TQueue FifoQueue or `std::priority_queue` of
     * `tuple<T, TriInd, VerticesArr3>`: badness, triangle, its vertices
     */
    template <typename TQueue>
    Unrefined refineTriangles(
        VertInd maxVerticesToInsert,
        RefinementCriterion::Enum refinementCriterion =
            RefinementCriterion::SmallestAngle,
        T refinementThreshold = degToRad(T(20)),
        std::vector<bool>* toEraseOrNull = NULL,
        T minEdgeLength = T(1e-6));
    /**
     * Find all fixed edges encroached by their opposed vertices
     * @return encroached fixed edges, sorted for deterministic order
     * @note can be used to scan the triangulation for the problems that
     * #refineTriangles was not able to resolve
     * @throw FinalizedError if triangulation was already finalized: finalizing
     * discards the vertex adjacency this relies on
     */
    EdgeVec findEncroachedFixedEdges() const;
    /**
     * Find triangles that don't fulfill the refinement criterion
     * @param refinementCriterion refinement strategy that is used to identify
     * bad triangles
     * @param refinementThreshold threshold value for refinement
     * @return indices of the triangles that are still bad
     * @note triangles whose smallest angle is enclosed by two fixed edges are
     * reported as well: such an angle comes from the input and can not be
     * refined (see Unrefined::sharpFixedCorner)
     * @note can be used to scan the triangulation for the problems that
     * #refineTriangles was not able to resolve
     */
    TriIndVec findUnrefinedTriangles(
        RefinementCriterion::Enum refinementCriterion =
            RefinementCriterion::SmallestAngle,
        T refinementThreshold = degToRad(T(20))) const;
    /**
     * Erase triangles adjacent to super triangle
     * @throw FinalizedError if triangulation was already finalized
     */
    void eraseSuperTriangle();
    /**
     * Erase triangles outside of constrained boundary using growing
     * @throw FinalizedError if triangulation was already finalized
     */
    void eraseOuterTriangles();
    /**
     * Erase triangles outside of constrained boundary and auto-detected holes
     *
     * @note detecting holes relies on layer peeling based on layer depth
     * @note supports overlapping or touching boundaries
     * @throw FinalizedError if triangulation was already finalized
     */
    void eraseOuterTrianglesAndHoles();
    /**
     * Collect triangles adjacent to super-triangle: same triangles that
     * #eraseSuperTriangle would remove.
     * @throw FinalizedError if triangulation was already finalized
     */
    std::vector<bool> collectSuperTriangle() const;
    /**
     * Collect triangles outside of constrained boundary: same triangles that
     * #eraseOuterTriangles would remove.
     * @throw FinalizedError if triangulation was already finalized
     */
    std::vector<bool> collectOuterTriangles() const;
    /**
     * Collect triangles outside of constrained boundary and auto-detected
     * holes: same triangles that #eraseOuterTrianglesAndHoles would remove.
     * @throw FinalizedError if triangulation was already finalized
     */
    std::vector<bool> collectOuterTrianglesAndHoles() const;
    /**
     * Remove super-triangle and marked triangles.
     * Adjust internal triangulation state accordingly.
     * @param removedTriangles flag `i` is true to remove triangle `i`.
     * Triangles without a flag are kept; extra flags are ignored.
     * @note pair with one of the `collectXXX` methods to combine erasing with
     * #refineTriangles
     * @note invalidates caller-held vertex indices and edges
     * @throw FinalizedError if triangulation was already finalized
     */
    void finalizeTriangulation(const std::vector<bool>& removedTriangles);

    /**
     * Check if the triangulation was finalized with `erase...` method and
     * super-triangle was removed.
     * @return true if triangulation is finalized, false otherwise
     */
    bool isFinalized() const;

    /**
     * Calculate depth of each triangle in constraint triangulation. Supports
     * overlapping boundaries.
     *
     * Perform depth peeling from super triangle to outermost boundary,
     * then to next boundary and so on until all triangles are traversed.@n
     * For example depth is:
     *  - 0 for triangles outside outermost boundary
     *  - 1 for triangles inside boundary but outside hole
     *  - 2 for triangles in hole
     *  - 3 for triangles in island and so on...
     * @return vector where element at index i stores depth of i-th triangle
     */
    std::vector<LayerDepth> calculateTriangleDepths() const;

    /**
     * Calculate constraint (fixed) edges from the triangles' fixed flags
     * @note Only edges of the triangles are returned. To get the dangling
     * edges, call it before finalizing the triangulation and subtract 3 from
     * the vertex indices to account for the super-triangle.
     * @return each fixed edge once, in triangle order
     */
    EdgeVec calculateFixedEdges() const;

#ifdef CDT_ENABLE_CALLBACK_HANDLER
    /**
     * Set user-provided callback handler
     * @warning callback handler must outlive the triangulation class
     * @warning triangulatio does not own the callback and does not try to free
     * it
     * @param callbackHandler pointer to the callback handler
     */
    void setCallbackHandler(ICallbackHandler* callbackHandler);
#endif
    /**
     * @defgroup Advanced Advanced Triangulation Methods
     * Advanced methods for manually modifying the triangulation from
     * outside. Please only use them when you know what you are doing.
     */
    /// @{

    /**
     * Flip an edge between two triangle.
     * @note Advanced method for manually modifying the triangulation from
     * outside. Please call it when you know what you are doing.
     * @param iT first triangle
     * @param iTopo second triangle
     */
    void flipEdge(TriInd iT, TriInd iTopo);

    /**
     * Flip edge between two triangles given all the information such as
     * triangle vertices and neighbors
     */
    void flipEdge(
        TriInd iT,
        TriInd iTopo,
        VertInd v1,
        VertInd v2,
        VertInd v3,
        VertInd v4,
        TriInd n1,
        TriInd n2,
        TriInd n3,
        TriInd n4);

    /**
     * Remove marked triangles.
     * Adjust internal triangulation state accordingly.
     * @param removedTriangles flag `i` is true to remove triangle `i`.
     * Triangles without a flag are kept; extra flags are ignored.
     */
    void removeTriangles(const std::vector<bool>& removedTriangles);

    /// Access internal vertex adjacent triangles
    TriIndVec& VertTrisInternal();
    /// Access internal vertex adjacent triangles
    const TriIndVec& VertTrisInternal() const;
    /// @}

private:
    /*____ Detail __*/
    void addSuperTriangle(const Box2d<T>& box);
    void addNewVertex(const V2d<T>& pos, TriInd iT);
    void insertVertex(VertInd iVert, VertInd walkStart);
    void ensureDelaunayByEdgeFlips(VertInd iV1);
    /// Flip fixed edges and return a list of flipped fixed edges
    std::vector<Edge>
    insertVertex_FlipFixedEdges(VertInd iV1, VertInd walkStart);

    /// State for an iteration of triangulate pseudo-polygon
    typedef tuple<IndexSizeType, IndexSizeType, TriInd, TriInd, Index>
        TriangulatePseudoPolygonTask;

    /**
     * Insert an edge into constraint Delaunay triangulation
     * @param edge edge to insert
     * @param originalEdge original edge inserted edge is part of
     * @param[in,out] remaining parts of the edge that still need to
     * be inserted
     * @param[in,out] tppIterations stack to be used for storing iterations of
     * triangulating pseudo-polygon
     * @note in-out state (@param remaining @param tppIterations) is shared
     * between different runs for performance gains (reducing memory
     * allocations)
     */
    void insertEdge(
        Edge edge,
        Edge originalEdge,
        EdgeVec& remaining,
        std::vector<TriangulatePseudoPolygonTask>& tppIterations);

    /**
     * Insert an edge or its part into constraint Delaunay triangulation
     * @param edge edge to insert
     * @param originalEdge original edge inserted edge is part of
     * @param[in,out] remainingStack parts of the edge that still need to
     * be inserted
     * @param[in,out] tppIterations stack to be used for storing iterations of
     * triangulating pseudo-polygon
     * @note in-out state (@param remaining @param tppIterations) is shared
     * between different runs for performance gains (reducing memory
     * allocations)
     */
    void insertEdgeIteration(
        Edge edge,
        Edge originalEdge,
        EdgeVec& remaining,
        std::vector<TriangulatePseudoPolygonTask>& tppIterations);

    /// State for iteration of conforming to edge
    typedef tuple<Edge, EdgeVec, BoundaryOverlapCount> ConformToEdgeTask;

    /**
     * Conform Delaunay triangulation to a fixed edge by recursively inserting
     * mid point of the edge and then conforming to its halves
     * @param edge fixed edge to conform to
     * @param originals original edges that new edge is piece of
     * @param overlaps count of overlapping boundaries at the edge. Only used
     * when re-introducing edge with overlaps > 0
     * @param[in,out] remaining remaining edge parts to be conformed to
     * @note in-out state (@param remaining @param reintroduce) is shared
     * between different runs for performance gains (reducing memory
     * allocations)
     */
    void conformToEdge(
        Edge edge,
        EdgeVec originals,
        BoundaryOverlapCount overlaps,
        std::vector<ConformToEdgeTask>& remaining);

    /**
     * Iteration of conform to fixed edge.
     * @param edge fixed edge to conform to
     * @param originals original edges that new edge is piece of
     * @param overlaps count of overlapping boundaries at the edge. Only used
     * when re-introducing edge with overlaps > 0
     * @param[in,out] remaining remaining edge parts
     * @note in-out state (@param remaining @param reintroduce) is shared
     * between different runs for performance gains (reducing memory
     * allocations)
     */
    void conformToEdgeIteration(
        Edge edge,
        const EdgeVec& originals,
        BoundaryOverlapCount overlaps,
        std::vector<ConformToEdgeTask>& remaining);

    tuple<TriInd, VertInd, VertInd> intersectedTriangle(
        VertInd iA,
        const V2d<T>& a,
        const V2d<T>& b,
        T orientationTolerance = T(0)) const;
    /// Pushes indices of three resulting triangles to m_triStack
    void insertVertexInsideTriangle(VertInd v, TriInd iT);
    /// Pushes indices of four resulting triangles to m_triStack
    void insertVertexOnEdge(
        VertInd v,
        TriInd iT1,
        TriInd iT2,
        const bool doHandleFixedSplitEdge = false);
    array<TriInd, 2> trianglesAt(const V2d<T>& pos) const;
    array<TriInd, 2>
    walkingSearchTrianglesAt(VertInd iV, VertInd startVertex) const;
    /// Walk to the triangle at a given position
    /// @return triangle containing the position or no value when the position
    /// is outside of the triangulated area
    OptionalTriInd walkTriangles(VertInd startVertex, const V2d<T>& pos) const;
    /// Given triangle and its vertex find opposite triangle and the other three
    /// vertices and surrounding neighbors
    void edgeFlipInfo(
        TriInd iT,
        VertInd iV1,
        TriInd& iTopo,
        VertInd& iV2,
        VertInd& iV3,
        VertInd& iV4,
        TriInd& n1,
        TriInd& n2,
        TriInd& n3,
        TriInd& n4);
    bool isFlipNeeded(
        TriInd iT,
        TriInd iTopo,
        VertInd iV1,
        VertInd iV2,
        VertInd iV3,
        VertInd iV4,
        const bool doFlipFixedEdges = false) const;
    /// Flip check when a vertex belongs to the super-triangle
    bool isFlipNeededAtSuperTriangle(
        VertInd iV1,
        VertInd iV2,
        VertInd iV3,
        VertInd iV4) const;
    /// Check if fixed edges forbid flipping edge v2-v4
    bool isFlipBlockedByFixedEdges(
        const Triangle& t,
        const Triangle& tOpo,
        VertInd iV1,
        VertInd iV2,
        VertInd iV3,
        VertInd iV4,
        bool doFlipFixedEdges) const;
    /// Check if two fixed edges are pieces of the same original input edge
    bool isSameOriginalEdge(const Edge& e1, const Edge& e2) const;
    bool isRefinementNeeded(
        const Triangle& tri,
        RefinementCriterion::Enum refinementCriterion,
        T refinementThreshold) const;
    T triangleBadness(
        const Triangle& tri,
        RefinementCriterion::Enum refinementCriterion) const;
    /// Check if the triangle's smallest angle is enclosed by two fixed edges:
    /// such an angle comes from the input and can not be made any larger
    bool isSmallestAngleFixed(const Triangle& tri) const;
    /// Check if edge is encroached by its opposed vertices
    bool isEdgeEncroached(const Edge& edge) const;
    bool isEdgeEncroachedBy(const Edge& edge, const V2d<T>& v) const;
    /// Find all fixed edges encroached by a vertex that is about to be added
    /// at a given position
    /// @param v position of the vertex
    /// @param iT triangle containing the position
    EdgeVec edgesEncroachedBy(const V2d<T>& v, TriInd iT);
    /// Recursively split encroached edges
    TriIndVec resolveEncroachedEdges(
        EdgeQueue encroachedEdges,
        VertInd& newVertBudget,
        VertInd steinerVerticesOffset,
        const V2d<T>* circumcenterOrNull,
        RefinementCriterion::Enum refinementCriterion,
        T badTriangleThreshold,
        std::vector<bool>* toEraseOrNull,
        T minEdgeLength,
        Unrefined& unrefined);
    OptionalVertInd splitEncroachedEdge(
        Edge edge,
        VertInd steinerVerticesOffset,
        std::vector<bool>* toEraseOrNull,
        Unrefined& unrefined);
    void changeNeighbor(TriInd iT, TriInd oldNeighbor, TriInd newNeighbor);
    void changeNeighbor(
        TriInd iT,
        VertInd iVedge1,
        VertInd iVedge2,
        TriInd newNeighbor);
    void triangulatePseudoPolygon(
        const std::vector<VertInd>& poly,
        const std::vector<IndexSizeType>& outerSlots,
        TriIndVec& outerTris,
        TriInd iT,
        TriInd iN,
        std::vector<TriInd>& trianglesToReuse,
        std::vector<TriangulatePseudoPolygonTask>& iterations);
    void triangulatePseudoPolygonIteration(
        const std::vector<VertInd>& poly,
        const std::vector<IndexSizeType>& outerSlots,
        TriIndVec& outerTris,
        std::vector<TriInd>& trianglesToReuse,
        std::vector<TriangulatePseudoPolygonTask>& iterations);
    IndexSizeType findDelaunayPoint(
        const std::vector<VertInd>& poly,
        IndexSizeType iA,
        IndexSizeType iB) const;
    TriInd addTriangle(const Triangle& t);
    TriInd addTriangle();
    VertInd verticesCount() const;
    TriInd trianglesCount() const;
    std::vector<bool> growToBoundary(std::stack<TriInd> seeds) const;
    void fixEdge(const Edge& edge);
    /**
     *  Split existing constraint (fixed) edge
     * @param edge fixed edge to split
     * @param iSplitVert index of the vertex to be used as a split vertex
     */
    void splitFixedEdge(const Edge& edge, const VertInd iSplitVert);
    /**
     * Add a vertex that splits an edge into the triangulation
     * @param splitVert position of split vertex
     * @param iT index of a first triangle adjacent to the split edge
     * @param iTopo index of a second triangle adjacent to the split edge
     * (opposed to the first triangle)
     * @param vertexType what the split vertex is added for: only used to
     * report the vertex to a callback handler
     * @return index of a newly added split vertex
     */
    VertInd addSplitEdgeVertex(
        const Edge& edge,
        const V2d<T>& splitVert,
        const TriInd iT,
        const TriInd iTopo,
        const AddVertexType::Enum vertexType);
    /**
     * Split fixed edge and add a split vertex into the triangulation
     * @param edge fixed edge to split
     * @param splitVert position of split vertex
     * @param iT index of a first triangle adjacent to the split edge
     * @param iTopo index of a second triangle adjacent to the split edge
     * (opposed to the first triangle)
     * @param vertexType what the split vertex is added for: only used to
     * report the vertex to a callback handler
     * @return index of a newly added split vertex, or no value when the split
     * vertex is invalid (see #isEdgeSplitVertexValid) and nothing was split
     */
    OptionalVertInd splitFixedEdgeAt(
        const Edge& edge,
        const V2d<T>& splitVert,
        const TriInd iT,
        const TriInd iTopo,
        const AddVertexType::Enum vertexType);
    /**
     * Check that a computed fixed-edge split vertex can be safely inserted.
     *
     * Splitting fans four triangles around the split vertex, so all of them are
     * wound correctly only if the (floating-point-rounded) vertex lies strictly
     * inside the kernel of the quadrilateral formed by the two triangles being
     * split. Containment in one of them is not enough: the quadrilateral can be
     * non-convex.
     * @param splitVert position of the candidate split vertex
     * @param iT index of a first triangle adjacent to the split edge
     * @param iTopo index of a second triangle adjacent to the split edge
     * @return true if the split vertex can be inserted
     */
    bool isEdgeSplitVertexValid(
        const V2d<T>& splitVert,
        TriInd iT,
        TriInd iTopo) const;
    /**
     * Convert an internal edge to the original input edge it represents:
     * resolve edge pieces to their original and drop the super-triangle vertex
     * offset. Used to report meaningful edges in constraint-related exceptions.
     * @param e internal edge
     * @return corresponding original input edge
     */
    Edge originalInputEdge(const Edge& e) const;
    /**
     * Bounds-checked triangle access (like std::vector::at but throwing
     * CDT::Error). Guards against dereferencing a 'noNeighbor' index, e.g. when
     * an edge-insertion walk reaches the triangulation boundary.
     * @param iT triangle index
     * @return triangle at the given index
     */
    const Triangle& triangleAt(TriInd iT) const;
    /**
     * Depth-peel a layer in triangulation, used when calculating triangle
     * depths
     *
     * It takes starting seed triangles, traverses neighboring triangles, and
     * assigns given layer depth to the traversed triangles. Traversal is
     * blocked by constraint edges. Triangles behind constraint edges are
     * recorded as seeds of deeper layers.
     *
     * @param seeds indices of seed triangles
     * @param layerDepth current layer's depth to mark triangles with
     * @param[in, out] triDepths depths of triangles
     * @param[in, out] seedsByDepth seeds of deeper layers indexed by depth
     */
    void peelLayer(
        const TriIndVec& seeds,
        LayerDepth layerDepth,
        std::vector<LayerDepth>& triDepths,
        std::vector<TriIndVec>& seedsByDepth) const;

    void insertVertices_Hilbert(VertInd superGeomVertCount);
    std::pair<TriInd, TriInd> edgeTriangles(VertInd a, VertInd b) const;
    bool hasEdge(VertInd a, VertInd b) const;
    bool isFixedEdge(const Edge& edge) const;
    /// Set fixed flags of an existing edge in both its triangles
    void markFixedEdge(const Edge& edge);
    /// Vertex opposed to a non-fixed edge that lies on it within tolerance
    /// @param tris triangles of the edge from edgeTriangles(v1, v2)
    VertInd opposedVertexOnEdge(
        const Edge& edge,
        const std::pair<TriInd, TriInd>& tris,
        T tolerance) const;
    bool
    hasAnotherFixedEdgeAtSmallAngle(VertInd v, const Edge& excludeEdge) const;
    void setAdjacentTriangle(const VertInd v, const TriInd t);
    void pivotVertexTriangleCW(VertInd v);

    IntersectingConstraintEdges::Enum m_intersectingEdgesStrategy;
    T m_minDistToConstraintEdge;
    TriIndVec m_vertTris; /// one triangle adjacent to each vertex
    TriIndVec m_triStack; /// reused edge-flip stack
    TriIndVec m_traversedTris;
    std::vector<VertInd> m_polyL;
    std::vector<VertInd> m_polyR;
    TriIndVec m_intersected;
    TriIndVec m_outerTris; /// pseudo-polygons: outer triangle per edge slot
    std::vector<IndexSizeType> m_outerSlotsL;
    std::vector<IndexSizeType> m_outerSlotsR;
    std::vector<bool> m_crossedMask;
    std::vector<bool> m_traversedMask;
#ifdef CDT_ENABLE_CALLBACK_HANDLER
    ICallbackHandler* m_callbackHandler; /// user-provided callback handler
#endif
};

/// @}
/// @}

//-----------------------
// Triangulation methods
//-----------------------
template <typename T>
template <
    typename TVertexIter,
    typename TGetVertexCoordX,
    typename TGetVertexCoordY>
void Triangulation<T>::insertVertices(
    const TVertexIter first,
    const TVertexIter last,
    TGetVertexCoordX getX,
    TGetVertexCoordY getY)
{
    if(isFinalized())
        handleException(FinalizedError(CDT_SOURCE_LOCATION));

    const bool isFirstTime = vertices.empty();
    if(!isFirstTime) // super-triangle is sized by the first call and is fixed
    {
        // check before adding any vertex to leave triangulation unchanged
        for(TVertexIter it = first; it != last; ++it)
        {
            const PtTriLocation::Enum location = locatePointTriangle(
                V2d<T>(getX(*it), getY(*it)),
                vertices[0],
                vertices[1],
                vertices[2]);
            if(location != PtTriLocation::Inside)
            {
                handleException(Error(
                    "Vertex is not strictly inside the super-triangle",
                    CDT_SOURCE_LOCATION));
            }
        }
    }

    //
    // performance optimization: pre-allocate triangles and vertices
    //
    const std::size_t nNewVertices = std::distance(first, last);
    std::size_t exactCapacityTriangles = triangles.size() + 2 * nNewVertices;
    std::size_t exactCapacityVertices = vertices.size() + nNewVertices;
    if(isFirstTime) // account for adding super-triangle on the first run
    {
        exactCapacityTriangles += 1;
        exactCapacityVertices += nSuperTriVerts;
    }
    std::size_t capacityTriangles = exactCapacityTriangles;
    std::size_t capacityVertices = exactCapacityVertices;
    // to avoid re-allocation and unused memory
    // over-allocate by a fixed factor
    // when constraint edge intersections are resolved and vertices are many
    // because vertex is added for each intersection
    // and total number of intersections is unknown
    const VertInd overAllocationVerticesThreshold(1000);
    const std::size_t overAllocationFraction(10);
    const bool isOverPreAllocated =
        m_intersectingEdgesStrategy ==
            IntersectingConstraintEdges::TryResolve &&
        VertInd(nNewVertices) >= overAllocationVerticesThreshold;
    if(isOverPreAllocated)
    {
        capacityTriangles += capacityTriangles / overAllocationFraction;
        capacityVertices += capacityVertices / overAllocationFraction;
    }
    triangles.reserve(capacityTriangles);
    vertices.reserve(capacityVertices);
    m_vertTris.reserve(capacityVertices);

    Box2d<T> box;
    if(isFirstTime)
    {
        box.envelopPoints(first, last, getX, getY);
        addSuperTriangle(box);
    }
    const VertInd nExistingVerts = verticesCount();

    for(TVertexIter it = first; it != last; ++it)
        addNewVertex(V2d<T>(getX(*it), getY(*it)), noNeighbor);

    insertVertices_Hilbert(nExistingVerts);

// make sure pre-allocation was correct
#ifdef CDT_ENABLE_CALLBACK_HANDLER
    assert(
        !m_callbackHandler || m_callbackHandler->isAbortCalculation() ||
        (vertices.size() == exactCapacityVertices));
    assert(
        !m_callbackHandler || m_callbackHandler->isAbortCalculation() ||
        (triangles.size() == exactCapacityTriangles));
#else
    assert(vertices.size() == exactCapacityVertices);
    assert(triangles.size() == exactCapacityTriangles);
#endif
}

template <typename T>
template <
    typename TEdgeIter,
    typename TGetEdgeVertexStart,
    typename TGetEdgeVertexEnd>
void Triangulation<T>::insertEdges(
    TEdgeIter first,
    const TEdgeIter last,
    TGetEdgeVertexStart getStart,
    TGetEdgeVertexEnd getEnd)
{
    if(isFinalized())
        handleException(FinalizedError(CDT_SOURCE_LOCATION));

    std::vector<TriangulatePseudoPolygonTask> tppIterations;
    EdgeVec remaining;
    for(; first != last; ++first)
    {
#ifdef CDT_ENABLE_CALLBACK_HANDLER
        if(m_callbackHandler && m_callbackHandler->isAbortCalculation())
        {
            return;
        }
#endif
        // +3 to account for super-triangle vertices
        const Edge edge(
            VertInd(getStart(*first) + nSuperTriVerts),
            VertInd(getEnd(*first) + nSuperTriVerts));
        insertEdge(edge, edge, remaining, tppIterations);
    }
}

template <typename T>
template <
    typename TEdgeIter,
    typename TGetEdgeVertexStart,
    typename TGetEdgeVertexEnd>
void Triangulation<T>::conformToEdges(
    TEdgeIter first,
    const TEdgeIter last,
    TGetEdgeVertexStart getStart,
    TGetEdgeVertexEnd getEnd)
{
    if(isFinalized())
        handleException(FinalizedError(CDT_SOURCE_LOCATION));

    // state shared between different runs for performance gains
    std::vector<ConformToEdgeTask> remaining;
    for(; first != last; ++first)
    {
#ifdef CDT_ENABLE_CALLBACK_HANDLER
        if(m_callbackHandler && m_callbackHandler->isAbortCalculation())
        {
            return;
        }
#endif
        // +3 to account for super-triangle vertices
        const Edge e(
            VertInd(getStart(*first) + nSuperTriVerts),
            VertInd(getEnd(*first) + nSuperTriVerts));
        conformToEdge(e, EdgeVec(1, e), 0, remaining);
    }
}

} // namespace CDT

#ifndef CDT_USE_AS_COMPILED_LIBRARY
#include "Triangulation.hpp"
#endif

#endif // header-guard
