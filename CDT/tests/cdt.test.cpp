#include <CDT.h>
#include <predicates.h>
#include <VerifyTopology.h>

#include <catch2/benchmark/catch_benchmark.hpp>
#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <numeric>
#include <random>
#include <sstream>

using namespace CDT;

constexpr bool updateFiles = false;

using CoordTypes = std::tuple<float, double>;
template <class CoordType>
using Vertices = std::vector<V2d<CoordType> >;

#define ENHANCED_THROW(ExceptionType, message)                                 \
    throw ExceptionType(                                                       \
        std::string(message) + " in " + __FILE__ + ':' +                       \
        std::to_string(__LINE__) + ':' + __func__)

namespace CDT
{

bool operator<(const Triangle& lhs, const Triangle& rhs)
{
    for(Index i(0); i < Index(3); ++i)
    {
        if(lhs.vertices[i] == rhs.vertices[i])
            continue;
        return lhs.vertices[i] < rhs.vertices[i];
    }
    return false;
}

} // namespace CDT

namespace
{

template <typename T, typename TNearPointLocator>
EdgeUSet extractAllEdges(const CDT::Triangulation<T, TNearPointLocator>& cdt)
{
    EdgeUSet out;
    for(const auto& t : cdt.triangles)
    {
        for(std::size_t i = 0; i < 3; ++i)
        {
            out.insert(Edge(t.vertices[i], t.vertices[(i + 1) % 3]));
        }
    }
    return out;
}

std::ostream& operator<<(std::ostream& o, const Edge& e)
{
    o << e.v1() << " " << e.v2() << '\n';
    return o;
}

[[maybe_unused]] std::ostream&
operator<<(std::ostream& o, const std::vector<Edge>& edges)
{
    for(const auto& e : edges)
        o << e;
    return o;
}

[[maybe_unused]] std::vector<Edge> sortedEdges(const EdgeUSet& edges)
{
    std::vector<Edge> out(edges.begin(), edges.end());
    std::sort(out.begin(), out.end());
    return out;
}

template <typename T>
std::pair<Vertices<T>, std::vector<Edge> >
readInputFromFile(const std::string& fileName)
{
    std::ifstream f(fileName);
    if(!f.is_open())
    {
        ENHANCED_THROW(
            std::runtime_error, "Could not open file '" + fileName + '\'');
    }
    f.precision(std::numeric_limits<T>::digits10 + 1);
    IndexSizeType nVerts;
    IndexSizeType nEdges;
    f >> nVerts >> nEdges;

    // Read vertices
    Vertices<T> vv;
    vv.reserve(nVerts);
    for(std::size_t i = 0; i < nVerts; ++i)
    {
        T x, y;
        f >> x >> y;
        vv.emplace_back(x, y);
    }
    // Read edges
    std::vector<Edge> ee;
    for(std::size_t i = 0; i < nEdges; ++i)
    {
        VertInd v1, v2;
        f >> v1 >> v2;
        ee.emplace_back(v1, v2);
    }
    return std::make_pair(vv, ee);
}

template <typename T>
void saveInputToFile(
    const std::string& fileName,
    const Vertices<T>& vv,
    const std::vector<Edge>& ee)
{
    std::ofstream f(fileName);
    if(!f.is_open())
    {
        ENHANCED_THROW(std::runtime_error, "Could not open file");
    }
    IndexSizeType nVerts;
    IndexSizeType nEdges;
    f << vv.size() << ' ' << ee.size() << '\n';
    for(const auto& v : vv)
    {
        f << v.x << ' ' << v.y << '\n';
    }
    for(const auto& e : ee)
    {
        f << e.v1() << ' ' << e.v2() << '\n';
    }
}

template <typename T, typename TNearPointLocator>
void inputFromFile(
    CDT::Triangulation<T, TNearPointLocator>& cdt,
    const std::string& filename)
{
    const auto [vv, ee] = readInputFromFile<T>(filename);
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
}

template <typename T, typename TNearPointLocator>
void saveToOff(
    const std::string& filename,
    const CDT::Triangulation<T, TNearPointLocator>& cdt)
{
    std::ofstream fout(filename);
    if(!fout.is_open())
    {
        ENHANCED_THROW(
            std::runtime_error, "Save can't open file for writing OFF");
    }
    fout.precision(std::numeric_limits<T>::digits10 + 1);
    fout << "OFF\n";
    fout << cdt.vertices.size() << ' ' << cdt.triangles.size() << " 0\n";
    // Write vertices
    for(const auto& v : cdt.vertices)
    {
        fout << v.x << ' ' << v.y << ' ' << 0 << "\n";
    }
    // Write faces
    for(const auto& t : cdt.triangles)
    {
        fout << "3 " << t.vertices[0] << ' ' << t.vertices[1] << ' '
             << t.vertices[2] << "\n";
    }
    fout.close();
}

} // namespace

TEMPLATE_LIST_TEST_CASE("Triangulation Tests", "", CoordTypes)
{
    auto cdt = Triangulation<TestType>();
    cdt.insertVertices(Vertices<TestType>{{0, 0}, {1, 1}, {3, 1}, {3, 0}});
    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(cdt.vertices.size() == std::size_t(4 + 3));
    REQUIRE(cdt.fixedEdges.size() == std::size_t(0));
    REQUIRE(cdt.triangles.size() == std::size_t(9));
    SECTION("Edges have indices offsetted by 3 because of super-triangle")
    {
        const auto edges = extractAllEdges(cdt);
        REQUIRE(edges.count(Edge(VertInd(1 + 3), VertInd(3 + 3))));
    }
    SECTION(
        "Erasing super-triangle affects indices in edges and triangle count")
    {
        cdt.eraseSuperTriangle();
        REQUIRE(CDT::verifyTopology(cdt));
        REQUIRE(cdt.triangles.size() == std::size_t(2));
        const auto edges = extractAllEdges(cdt);
        REQUIRE(edges.count(Edge(VertInd(1), VertInd(3))));
    }
    SECTION("Adding a constraint edge")
    {
        const auto constraintEdge = Edge(VertInd(0), VertInd(2));
        cdt.insertEdges(std::vector<Edge>{constraintEdge});
        cdt.eraseSuperTriangle();
        REQUIRE(CDT::verifyTopology(cdt));
        REQUIRE(cdt.vertices.size() == std::size_t(4));
        REQUIRE(cdt.fixedEdges.size() == std::size_t(1));
        REQUIRE(cdt.triangles.size() == std::size_t(2));
        REQUIRE(cdt.fixedEdges.count(constraintEdge));
        const auto edges = extractAllEdges(cdt);
        REQUIRE(edges.count(constraintEdge));
    }
}

namespace
{

Triangle makeSmallestIndexFirst(const Triangle& t)
{
    const auto& vv = t.vertices;
    const Index iStart = vv[0] < vv[1] ? Index(vv[0] < vv[2] ? 0 : 2)
                                       : Index(vv[1] < vv[2] ? 1 : 2);
    Triangle out;
    for(Index i(0); i < Index(3); ++i)
    {
        const auto j = Index((iStart + i) % 3);
        out.vertices[i] = t.vertices[j];
        out.neighbors[i] = t.neighbors[j];
    }
    return out;
}

// return mapping of index in a not sorted array to index in sorted array
template <typename RandomIt>
auto sort_mapping(RandomIt cbegin, RandomIt cend)
{
    auto len = std::distance(cbegin, cend);
    std::vector<size_t> perm(len);
    std::iota(perm.begin(), perm.end(), 0U);
    std::sort(perm.begin(), perm.end(), [&](const size_t& a, const size_t& b) {
        return *(cbegin + a) < *(cbegin + b);
    });
    std::vector<size_t> map(len);
    for(size_t i = 0; i < perm.size(); ++i)
        map[perm[i]] = i;
    return map;
}

/// Triangulation topology stored in a sorted way that makes it easy to perform
/// baseline comparisons
struct TriangulationTopo
{
    TriangleVec triangles;
    EdgeVec fixedEdges;
    std::map<Edge, BoundaryOverlapCount> overlapCount;
    std::map<Edge, EdgeVec> pieceToOriginals;

    TriangulationTopo() = default;

    template <typename T, typename TNearPointLocator>
    TriangulationTopo(const Triangulation<T, TNearPointLocator>& cdt)
        : triangles(cdt.triangles)
        , fixedEdges(cdt.fixedEdges.begin(), cdt.fixedEdges.end())
        , overlapCount(cdt.overlapCount.begin(), cdt.overlapCount.end())
        , pieceToOriginals(
              cdt.pieceToOriginals.begin(),
              cdt.pieceToOriginals.end())
    {
        for(auto& t : triangles)
        {
            t = makeSmallestIndexFirst(t);
        }
        std::sort(fixedEdges.begin(), fixedEdges.end());
        const auto sortMapping =
            sort_mapping(triangles.begin(), triangles.end());
        std::sort(triangles.begin(), triangles.end());
        // remap neighbor indices according to new sorted order
        for(auto& t : triangles)
        {
            for(auto& n : t.neighbors)
            {
                if(n != noNeighbor)
                {
                    n = TriInd(sortMapping[n]);
                }
            }
        }
    }

    void read(std::istream& f)
    {
        if(!f.good())
        {
            ENHANCED_THROW(std::runtime_error, "Could not open file");
        }
        std::size_t size;

        triangles = TriangleVec();
        f >> size;
        triangles.resize(size);
        for(auto& t : triangles)
        {
            for(auto& v : t.vertices)
                f >> v;
            for(auto& n : t.neighbors)
                f >> n;
        }

        fixedEdges = EdgeVec();
        f >> size;
        fixedEdges.reserve(size);
        VertInd v1, v2;
        for(IndexSizeType i = 0; i < size; ++i)
        {
            f >> v1 >> v2;
            fixedEdges.emplace_back(v1, v2);
        }

        overlapCount = std::map<Edge, BoundaryOverlapCount>();
        BoundaryOverlapCount boc;
        f >> size;
        for(IndexSizeType i = 0; i < size; ++i)
        {
            f >> v1 >> v2 >> boc;
            overlapCount[Edge(v1, v2)] = boc;
        }

        pieceToOriginals = std::map<Edge, EdgeVec>();
        f >> size;
        std::size_t edgeVecSize;
        for(IndexSizeType i = 0; i < size; ++i)
        {
            f >> v1 >> v2 >> edgeVecSize;
            const auto e = Edge(v1, v2);
            auto edges = EdgeVec();
            edges.reserve(edgeVecSize);
            for(IndexSizeType j = 0; j < edgeVecSize; ++j)
            {
                f >> v1 >> v2;
                edges.emplace_back(v1, v2);
            }
            pieceToOriginals[e] = edges;
        }
    }

    void write(std::ostream& f) const
    {
        if(!f.good())
        {
            ENHANCED_THROW(std::runtime_error, "Could not open file");
        }
        f << triangles.size() << '\n';
        for(const auto& t : triangles)
        {
            const auto& vv = t.vertices;
            const auto& nn = t.neighbors;
            f << vv[0] << ' ' << vv[1] << ' ' << vv[2] << "   " << nn[0] << ' '
              << nn[1] << ' ' << nn[2] << '\n';
        }
        f << '\n' << fixedEdges.size() << '\n';
        for(const auto& e : fixedEdges)
        {
            f << e.v1() << ' ' << e.v2() << '\n';
        }
        f << '\n' << overlapCount.size() << '\n';
        for(const auto& oc : overlapCount)
        {
            f << oc.first.v1() << ' ' << oc.first.v2() << "    " << oc.second
              << '\n';
        }
        f << '\n' << pieceToOriginals.size() << '\n';
        for(const auto& pto : pieceToOriginals)
        {
            f << pto.first.v1() << ' ' << pto.first.v2() << '\n'
              << "    " << pto.second.size() << '\n';
            for(const auto& e : pto.second)
            {
                f << "    " << e.v1() << ' ' << e.v2() << '\n';
            }
        }
    }
    void writeToFile(const std::string& filename) const
    {
        std::ofstream f(filename);
        if(!f.is_open())
        {
            ENHANCED_THROW(std::runtime_error, "Can't open file for writing");
        }
        write(f);
    }
};

template <typename T, typename TNearPointLocator>
std::string topologyString(const CDT::Triangulation<T, TNearPointLocator>& cdt)
{
    std::ostringstream out;
    TriangulationTopo(cdt).write(out);
    return out.str();
}

template <typename T, typename TNearPointLocator>
void topologyToFile(
    const std::string& filename,
    const CDT::Triangulation<T, TNearPointLocator>& cdt)
{
    std::ofstream out(filename);
    TriangulationTopo(cdt).write(out);
}

std::string topologyString(const std::string& filename)
{
    std::ifstream ifs(filename);
    return std::string(std::istreambuf_iterator<char>(ifs), {});
}

} // namespace

TEMPLATE_LIST_TEST_CASE(
    "Test triangulation topology read/write",
    "",
    CoordTypes)
{
    const auto [vv, ee] =
        readInputFromFile<TestType>("inputs/corner cases.txt");
    auto cdt = Triangulation<TestType>(
        CDT::VertexInsertionOrder::Auto,
        CDT::IntersectingConstraintEdges::TryResolve,
        0.);
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    cdt.eraseSuperTriangle();
    const auto topo = TriangulationTopo(cdt);
    std::ostringstream out_s;
    topo.write(out_s);
    std::istringstream in_s(out_s.str());
    TriangulationTopo topo2;
    topo2.read(in_s);
    std::ostringstream out_s2;
    topo2.write(out_s2);
    REQUIRE(out_s.str() == out_s2.str());
}

namespace
{

std::string to_string(const VertexInsertionOrder::Enum& vio)
{
    switch(vio)
    {
    case VertexInsertionOrder::AsProvided:
        return "as-provided";
    case VertexInsertionOrder::Auto:
        return "auto";
    }
    ENHANCED_THROW(std::runtime_error, "Reached unreachable");
}

std::string to_string(const IntersectingConstraintEdges::Enum& ice)
{
    switch(ice)
    {
    case IntersectingConstraintEdges::DontCheck:
        return "no-check";
    case IntersectingConstraintEdges::NotAllowed:
        return "ignore";
    case IntersectingConstraintEdges::TryResolve:
        return "resolve";
    }
    ENHANCED_THROW(std::runtime_error, "Reached unreachable");
}

} // namespace

TEMPLATE_LIST_TEST_CASE(
    "Ground truth tests: constraint triangulation",
    "",
    CoordTypes)
{
    const auto inputFile = GENERATE(
        as<std::string>{},
        "Capital A.txt",
        "cdt.txt",
        "ditch.txt",
        "double-hanging.txt",
        "gh_issue.txt",
        "guitar no box.txt",
        "Hanging.txt",
        "Hanging2.txt",
        "island.txt",
        "issue-142-double-hanging-edge.txt",
        "issue-42-full-boundary-overlap.txt",
        "issue-42-hole-overlaps-bondary.txt",
        "issue-42-multiple-boundary-overlaps-conform-to-edge.txt",
        "issue-42-multiple-boundary-overlaps.txt",
        "issue-65-wrong-edges.txt",
        "kidney.txt",
        "Letter u.txt",
        "OnEdge.txt",
        "overlapping constraints.txt",
        "overlapping constraints2.txt",
        "points_on_constraint_edge.txt",
        "ProblematicCase1.txt",
        "regression_issue_38_wrong_hull_small.txt",
        "square with crack.txt",
        "test_data_small.txt",
        "triple-hanging-flipped.txt",
        "triple-hanging.txt",
        "unit square.txt");

    const auto typeSpecific = std::unordered_set<std::string>{
        "guitar no box.txt",
        "issue-42-full-boundary-overlap.txt",
        "issue-42-multiple-boundary-overlaps-conform-to-edge.txt",
        "issue-42-multiple-boundary-overlaps.txt",
        "overlapping constraints.txt"};

    const std::string typeString =
        typeSpecific.count(inputFile)
            ? sizeof(TestType) == sizeof(double) ? "f64_" : "f32_"
            : "";

    const auto order =
        GENERATE(VertexInsertionOrder::AsProvided, VertexInsertionOrder::Auto);
    const auto intersectingEdgesStrategy = GENERATE(
        IntersectingConstraintEdges::NotAllowed,
        IntersectingConstraintEdges::TryResolve);
    const auto minDistToConstraintEdge = 0.;

    auto cdt = Triangulation<TestType>(
        order, intersectingEdgesStrategy, minDistToConstraintEdge);
    const auto [vv, ee] = readInputFromFile<TestType>("inputs/" + inputFile);
    const DuplicatesInfo di = FindDuplicates<TestType>(
        vv.begin(), vv.end(), getX_V2d<TestType>, getY_V2d<TestType>);
    INFO("Input file is '" + inputFile + "'");
    REQUIRE(di.duplicates.empty());
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(CDT::eachVertexHasNeighborTriangle(cdt));

    // make true to update expected files (development purposes only)
    const auto outputFileBase = "expected/" +
                                inputFile.substr(0, inputFile.size() - 4) +
                                "__" + typeString + to_string(order) + "_" +
                                to_string(intersectingEdgesStrategy);
    SECTION("With super-triangle")
    {
        const auto outFile = outputFileBase + "_all.txt";
        INFO("Output file is '" + outFile + "'");
        if(updateFiles)
            topologyToFile(outFile, cdt);
        else
        {
            REQUIRE(topologyString(cdt) == topologyString(outFile));
        }
    }
    SECTION("Erase super-triangle")
    {
        const auto outFile = outputFileBase + "_super.txt";
        INFO("Output file is '" + outFile + "'");
        cdt.eraseSuperTriangle();
        if(updateFiles)
            topologyToFile(outFile, cdt);
        else
            REQUIRE(topologyString(cdt) == topologyString(outFile));
    }
    SECTION("Erase outer triangles")
    {
        const auto outFile = outputFileBase + "_outer.txt";
        INFO("Output file is '" + outFile + "'");
        cdt.eraseOuterTriangles();
        if(updateFiles)
            topologyToFile(outFile, cdt);
        else
            REQUIRE(topologyString(cdt) == topologyString(outFile));
    }
    SECTION("Auto detect holes and erase outer triangles")
    {
        const auto outFile = outputFileBase + "_auto.txt";
        INFO("Output file is '" + outFile + "'");
        cdt.eraseOuterTrianglesAndHoles();
        if(updateFiles)
            topologyToFile(outFile, cdt);
        else
            REQUIRE(topologyString(cdt) == topologyString(outFile));
    }
}

TEMPLATE_LIST_TEST_CASE(
    "Ground truth tests: conforming triangulation",
    "",
    CoordTypes)
{
    const auto inputFile = GENERATE(
        as<std::string>{},
        "Capital A.txt",
        "cdt.txt",
        "ditch.txt",
        "double-hanging.txt",
        "gh_issue.txt",
        "guitar no box.txt",
        "Hanging2.txt",
        "issue-142-double-hanging-edge.txt",
        "issue-42-multiple-boundary-overlaps.txt",
        "points_on_constraint_edge.txt",
        "ProblematicCase1.txt",
        "triple-hanging-flipped.txt",
        "triple-hanging.txt",
        "unit square.txt");

    const auto typeSpecific = std::unordered_set<std::string>{
        "guitar no box.txt",
        "issue-42-multiple-boundary-overlaps.txt",
    };

    const std::string typeString =
        typeSpecific.count(inputFile)
            ? sizeof(TestType) == sizeof(double) ? "f64_" : "f32_"
            : "";

    const auto order = VertexInsertionOrder::Auto;
    const auto intersectingEdgesStrategy =
        IntersectingConstraintEdges::NotAllowed;
    const auto minDistToConstraintEdge = 0.;

    auto cdt = Triangulation<TestType>(
        order, intersectingEdgesStrategy, minDistToConstraintEdge);
    const auto [vv, ee] = readInputFromFile<TestType>("inputs/" + inputFile);
    const DuplicatesInfo di = FindDuplicates<TestType>(
        vv.begin(), vv.end(), getX_V2d<TestType>, getY_V2d<TestType>);
    INFO("Input file is '" + inputFile + "'");
    REQUIRE(di.duplicates.empty());
    cdt.insertVertices(vv);
    cdt.conformToEdges(ee);
    REQUIRE(CDT::verifyTopology(cdt));

    // make true to update expected files (development purposes only)
    const auto outputFileBase =
        "expected/" + inputFile.substr(0, inputFile.size() - 4) +
        "__conforming_" + typeString + to_string(order) + "_" +
        to_string(intersectingEdgesStrategy);
    {
        const auto outFile = outputFileBase + "_auto.txt";
        INFO("Output file is '" + outFile + "'");
        cdt.eraseOuterTrianglesAndHoles();
        if(updateFiles)
            topologyToFile(outFile, cdt);
        else
            REQUIRE(topologyString(cdt) == topologyString(outFile));
    }
}

/// Count edges that don't fulfill the Delaunay condition
static std::size_t countNonDelaunayEdges(const Triangulation<double>& cdt)
{
    std::size_t count = 0;
    for(TriInd iT(0); iT < TriInd(cdt.triangles.size()); ++iT)
    {
        const Triangle& t = cdt.triangles[iT];
        for(Index i(0); i < Index(3); ++i)
        {
            const TriInd iN = t.neighbors[i];
            if(iN == noNeighbor || iN < iT)
                continue;
            const auto& a = cdt.vertices[t.vertices[0]];
            const auto& b = cdt.vertices[t.vertices[1]];
            const auto& c = cdt.vertices[t.vertices[2]];
            const auto& d = cdt.vertices[opposedVertex(cdt.triangles[iN], iT)];
            if(predicates::incircle(a.x, a.y, b.x, b.y, c.x, c.y, d.x, d.y) >
               0.)
            {
                ++count;
            }
        }
    }
    return count;
}

TEST_CASE("Conforming triangulation is Delaunay", "")
{
    // Conforming used to flip a fixed edge and conform to it again afterwards.
    // Without that the constraint (0, 1) is left non-Delaunay: the mid-point
    // added when conforming to (0, 3) lands inside its triangle's
    // circumcircle.
    const std::vector<V2d<double> > vertices = {
        {7., 3.},
        {0., 4.},
        {3., 1.},
        {0., 6.},
        {6., 8.},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(0), VertInd(3)},
    };
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vertices);
    cdt.conformToEdges(edges);
    cdt.eraseSuperTriangle();

    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(countNonDelaunayEdges(cdt) == std::size_t(0));
}

TEMPLATE_LIST_TEST_CASE("Ground truth tests: crossing edges", "", CoordTypes)
{
    const auto inputFile = GENERATE(
        as<std::string>{},
        "crossing-edges.txt",
        "issue-148-crossing-edges.txt");

    const auto order = VertexInsertionOrder::Auto;
    const auto intersectingEdgesStrategy =
        IntersectingConstraintEdges::TryResolve;
    const auto minDistToConstraintEdge = 0.;

    auto cdt = Triangulation<TestType>(
        order, intersectingEdgesStrategy, minDistToConstraintEdge);
    const auto [vv, ee] = readInputFromFile<TestType>("inputs/" + inputFile);
    const DuplicatesInfo di = FindDuplicates<TestType>(
        vv.begin(), vv.end(), getX_V2d<TestType>, getY_V2d<TestType>);
    INFO("Input file is '" + inputFile + "'");
    REQUIRE(di.duplicates.empty());
    const auto triangulationType =
        GENERATE(as<std::string>{}, "", "conforming_");
    cdt.insertVertices(vv);
    triangulationType == "" ? cdt.insertEdges(ee) : cdt.conformToEdges(ee);
    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(CDT::eachVertexHasNeighborTriangle(cdt));
    // make true to update expected files (development purposes only)
    const auto outputFileBase = "expected/" +
                                inputFile.substr(0, inputFile.size() - 4) +
                                "__" + triangulationType + to_string(order) +
                                "_" + to_string(intersectingEdgesStrategy);
    {
        const auto outFile = outputFileBase + "_all.txt";
        INFO("Output file is '" + outFile + "'");
        if(updateFiles)
            topologyToFile(outFile, cdt);
        else
            REQUIRE(topologyString(cdt) == topologyString(outFile));
    }
}

TEMPLATE_LIST_TEST_CASE("Inserting vertices in two batches", "", CoordTypes)
{
    const auto [vv, ee] =
        readInputFromFile<TestType>("inputs/Constrained Sweden.txt");
    auto cdt = Triangulation<TestType>(
        CDT::VertexInsertionOrder::Auto,
        CDT::IntersectingConstraintEdges::TryResolve,
        0.);
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    cdt.eraseOuterTrianglesAndHoles();

    const auto halfSize = vv.size() / 2;
    const auto vv_lo = Vertices<TestType>(vv.begin(), vv.begin() + halfSize);
    const auto vv_hi = Vertices<TestType>(vv.begin() + halfSize, vv.end());
    auto cdtBatches = Triangulation<TestType>(
        CDT::VertexInsertionOrder::Auto,
        CDT::IntersectingConstraintEdges::TryResolve,
        0.);
    cdtBatches.insertVertices(vv_lo);
    cdtBatches.insertVertices(vv_hi);
    cdtBatches.insertEdges(ee);
    cdtBatches.eraseOuterTrianglesAndHoles();

    REQUIRE(topologyString(cdt) == topologyString(cdtBatches));
}

TEMPLATE_LIST_TEST_CASE("Benchmarks", "[benchmark][.]", CoordTypes)
{
    SECTION("Constrained Sweden")
    {
        Vertices<TestType> vv;
        std::vector<Edge> ee;
        tie(vv, ee) =
            readInputFromFile<TestType>("inputs/Constrained Sweden.txt");
        BENCHMARK("Constrained Sweden (vertices only): As Provided")
        {
            auto cdt =
                Triangulation<TestType>(VertexInsertionOrder::AsProvided);
            cdt.insertVertices(vv);
        };
        BENCHMARK("Constrained Sweden (vertices only): Auto")
        {
            auto cdt = Triangulation<TestType>(VertexInsertionOrder::Auto);
            cdt.insertVertices(vv);
        };
        BENCHMARK("Constrained Sweden: As Provided")
        {
            auto cdt =
                Triangulation<TestType>(VertexInsertionOrder::AsProvided);
            cdt.insertVertices(vv);
            cdt.insertEdges(ee);
        };
        BENCHMARK("Constrained Sweden: Auto")
        {
            auto cdt = Triangulation<TestType>(VertexInsertionOrder::Auto);
            cdt.insertVertices(vv);
            cdt.insertEdges(ee);
        };
    }
}

TEST_CASE("Don't flip constraint edge when resolving intersection", "")
{
    const auto inputFile =
        std::string("dont_flip_constraint_when_resolving_intersection.txt");
    const auto order = VertexInsertionOrder::AsProvided;
    const auto intersectingEdgesStrategy =
        IntersectingConstraintEdges::TryResolve;
    const auto minDistToConstraintEdge = 1e-6;
    const auto outFile = "expected/" +
                         inputFile.substr(0, inputFile.size() - 4) + "__f64_" +
                         to_string(order) + "_" +
                         to_string(intersectingEdgesStrategy) + "_all.txt";

    const auto [vv, ee] = readInputFromFile<double>("inputs/" + inputFile);
    auto cdt = Triangulation<double>(
        order, intersectingEdgesStrategy, minDistToConstraintEdge);
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    REQUIRE(CDT::verifyTopology(cdt));

    if(updateFiles)
        topologyToFile(outFile, cdt);
    else
    {
        REQUIRE(topologyString(cdt) == topologyString(outFile));
    }
}

TEST_CASE(
    "Regression: resolving edges intersection with a hanging edge in a "
    "pseudo-polygon",
    "")
{
    const auto inputFile = std::string("HangingIntersection.txt");
    const auto order = VertexInsertionOrder::Auto;
    const auto intersectingEdgesStrategy =
        IntersectingConstraintEdges::TryResolve;
    const auto minDistToConstraintEdge = 1e-6;
    const auto outFile = "expected/" +
                         inputFile.substr(0, inputFile.size() - 4) + "__f64_" +
                         to_string(order) + "_" +
                         to_string(intersectingEdgesStrategy) + "_all.txt";

    const auto [vv, ee] = readInputFromFile<double>("inputs/" + inputFile);
    auto cdt = Triangulation<double>(
        order, intersectingEdgesStrategy, minDistToConstraintEdge);
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    REQUIRE(CDT::verifyTopology(cdt));

    if(updateFiles)
        topologyToFile(outFile, cdt);
    else
    {
        REQUIRE(topologyString(cdt) == topologyString(outFile));
    }
}

TEST_CASE("Regression: multiple hanging edges", "")
{
    const auto inputFile = std::string("HangingIntersection.txt");
    const auto order = VertexInsertionOrder::Auto;
    const auto intersectingEdgesStrategy =
        IntersectingConstraintEdges::TryResolve;
    const auto minDistToConstraintEdge = 1e-6;
    const auto outFile = "expected/" +
                         inputFile.substr(0, inputFile.size() - 4) + "__f64_" +
                         to_string(order) + "_" +
                         to_string(intersectingEdgesStrategy) + "_all.txt";

    const auto [vv, ee] = readInputFromFile<double>("inputs/" + inputFile);
    auto cdt = Triangulation<double>(
        order, intersectingEdgesStrategy, minDistToConstraintEdge);
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    REQUIRE(CDT::verifyTopology(cdt));

    if(updateFiles)
        topologyToFile(outFile, cdt);
    else
    {
        REQUIRE(topologyString(cdt) == topologyString(outFile));
    }
}

TEST_CASE("Regression test", "")
{
    const auto inputFile = std::string("debug2.txt");
    const auto [vv, ee] = readInputFromFile<double>("inputs/" + inputFile);
    auto cdt = Triangulation<double>(VertexInsertionOrder::Auto);
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    REQUIRE(CDT::verifyTopology(cdt));
}

TEST_CASE("Regression test issue #154 (1)", "")
{
    // Very large coordinate values lead to wrong super-triangle coordinates due
    // to the floating-point rounding
    auto cdt = Triangulation<double>{};
    cdt.insertVertices({
        {0.0, 1e38},
        {1.0, 1e38},
    });
    REQUIRE(CDT::verifyTopology(cdt));
    const auto outFile = "expected/154_1.txt";
    if(updateFiles)
        topologyToFile(outFile, cdt);
    else
    {
        REQUIRE(topologyString(cdt) == topologyString(outFile));
    }
}

TEST_CASE("Regression test issue #154 (2)", "")
{
    // Explanation: There was an incorrect assumptions that there are no 'loops'
    // in the pseudo-polygons, only 'hanging' edges. The loops are possible as
    // shown by this test case.
    auto cdt = Triangulation<double>{};
    cdt.insertVertices({
        {2.0, -2.18933983E-5},
        {-0.0896810815, -2.18407786E-5},
        {-2.19008489E-5, -7.64692231E-6},
        {8.73939061E-5, 0.00568488613},
        {-0.00142463227, -0.00142461748},
        {-7.67273832E-6, 8.7602064E-5},
        {0.00569847599, -0.00142463227},
        {-2.18156383E-5, -7.6295637E-6},
    });
    REQUIRE(CDT::verifyTopology(cdt));
    cdt.insertEdges({
        {VertInd(0), VertInd(1)},
    });
    REQUIRE(CDT::verifyTopology(cdt));
    const auto outFile = "expected/154_2.txt";
    if(updateFiles)
        topologyToFile(outFile, cdt);
    else
    {
        REQUIRE(topologyString(cdt) == topologyString(outFile));
    }
}

TEST_CASE("Regression test issue #154 (3)", "")
{
    // Explanation: There was an incorrect assumptions that there are no 'loops'
    // in the pseudo-polygons, only 'hanging' edges. The loops are possible as
    // shown by this test case.
    auto cdt = Triangulation<double>{};
    cdt.insertVertices({
        {-2.0, 1.47656155},
        {-6.40527344, -40.4999084},
        {0.0, -7.96960115},
        {-2.00152564, 1.46877956},
        {-2.70361328, -7.99999619},
        {-2.70465064, -7.99901962},
        {-7.97778273, -19.3754253},
        {7.96885204, -5.37488127},
        {-7.97180128, -39.7499695},
    });
    cdt.insertEdges({
        {VertInd(0), VertInd(8)},
    });
    REQUIRE(CDT::verifyTopology(cdt));
    const auto outFile = "expected/154_3.txt";
    if(updateFiles)
        topologyToFile(outFile, cdt);
    else
    {
        REQUIRE(topologyString(cdt) == topologyString(outFile));
    }
}

TEST_CASE("Regression test: hanging edge in pseudo-poly", "")
{
    auto [vv, ee] = readInputFromFile<double>("inputs/hanging3.txt");
    auto cdt = Triangulation<double>{};
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    REQUIRE(CDT::verifyTopology(cdt));
}

TEST_CASE("Regression test #174: super-triangle of tiny bounding box", "")
{
    auto cdt = Triangulation<double>{};
    const auto vv = Vertices<double>{
        {{45802.2779561576462583616375923, 169208.540894783218391239643097},
         {45802.2779561576317064464092255, 169208.540894783218391239643097},
         {45802.2779561576462583616375923, 169208.540894783247495070099831}},
    };
    REQUIRE_NOTHROW(cdt.insertVertices(vv));
    REQUIRE(CDT::verifyTopology(cdt));
    cdt.eraseSuperTriangle();
    REQUIRE(cdt.triangles.size() == std::size_t(1));
}

#ifdef CDT_ENABLE_CALLBACK_HANDLER

TEST_CASE("Callbacks test: count number of callback calls")
{
    auto [vv, ee] = readInputFromFile<double>("inputs/Capital A.txt");
    auto cdt = Triangulation<double>();
    // REQUIRE(sizeof(cdt) == 368);

// parameter names are used for documentation purposes, even if they are un-used
// in the interface's default implementation
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
    struct CallbackHandler final : public CDT::ICallbackHandler
    {
        void onAddSuperTriangle() override
        {
            ++nAddedTriangles;
            nAddedVertices += 3;
        }

        void onInsertVertexInsideTriangle(
            const TriInd iRepurposedTri,
            const TriInd iNewTri1,
            const TriInd iNewTri2) override
        {
            ++nModifiedTriangles;
            nAddedTriangles += 2;
        }

        void onInsertVertexOnEdge(
            const TriInd iRepurposedTri1,
            const TriInd iRepurposedTri2,
            const TriInd iNewTri1,
            const TriInd iNewTri2) override
        {
            nModifiedTriangles += 2;
            nAddedTriangles += 2;
        }

        virtual void onFlipEdge(const TriInd, const TriInd)
        {
            nModifiedTriangles += 2;
        }

        void onAddVertexStart(
            const VertInd iV,
            const AddVertexType::Enum vertexType) override
        {
            ++nAddedVertices;
        }

        void onAddEdgeStart(const Edge& edge) override
        {
            ++nAddedEdges;
        }

        void onReTriangulatePolygon(const std::vector<TriInd>& tris) override
        {
            nModifiedTriangles += tris.size();
        }

        std::size_t nAddedVertices = 0;
        std::size_t nModifiedTriangles = 0;
        std::size_t nAddedTriangles = 0;
        std::size_t nAddedEdges = 0;
    };

// parameter names are used for documentation purposes, even if they are
// un-used in the interface's default implementation
#pragma GCC diagnostic pop

    CallbackHandler callbackHandler;
    cdt.setCallbackHandler(&callbackHandler);

    try
    {
        cdt.insertVertices(vv);
        cdt.insertEdges(ee);
    }
    catch(...)
    {
        REQUIRE(false);
    }
    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(callbackHandler.nAddedVertices == 32);
    REQUIRE(callbackHandler.nAddedVertices == vv.size() + CDT::nSuperTriVerts);
    REQUIRE(callbackHandler.nModifiedTriangles == 168);
    REQUIRE(callbackHandler.nAddedTriangles == 59);
    REQUIRE(callbackHandler.nAddedTriangles == vv.size() * 2 + 1);
    REQUIRE(callbackHandler.nAddedEdges == ee.size());
}

TEST_CASE("Callbacks test: test aborting the calculation")
{
    auto [vv, ee] = readInputFromFile<double>("inputs/Capital A.txt");
    SECTION("Aborting vertex insertion")
    {
        auto cdt = Triangulation<double>();
        struct CallbackHandler final : public CDT::ICallbackHandler
        {
            void
            onAddVertexStart(const VertInd, const AddVertexType::Enum) override
            {
                ++n;
            }
            bool isAbortCalculation() const override
            {
                return n >= 17;
            }
            int n = 0;
        };
        CallbackHandler callbackHandler;
        cdt.setCallbackHandler(&callbackHandler);

        cdt.insertVertices(vv);
        REQUIRE(callbackHandler.n == 17);
    }
    SECTION("Aborting constraint edge insertion")
    {
        struct CallbackHandler final : public CDT::ICallbackHandler
        {
            void onAddEdgeStart(const Edge& /*edge*/) override
            {
                ++n;
            }
            bool isAbortCalculation() const override
            {
                return n >= 17;
            }
            int n = 0;
        };

        SECTION("Constraint triangulation")
        {
            auto cdt = Triangulation<double>();
            CallbackHandler callbackHandler;
            cdt.setCallbackHandler(&callbackHandler);
            cdt.insertVertices(vv);
            cdt.insertEdges(ee);
            REQUIRE(callbackHandler.n == 17);
        }
        SECTION("Conforming triangulation")
        {
            auto cdt = Triangulation<double>();
            CallbackHandler callbackHandler;
            cdt.setCallbackHandler(&callbackHandler);
            cdt.insertVertices(vv);
            cdt.conformToEdges(ee);
            REQUIRE(callbackHandler.n == 17);
        }
    }
}

TEST_CASE("Callbacks test: vertices added by refinement report their type")
{
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {10., 0.},
        {10., 10.},
        {0., 10.},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(0)},
    };

// parameter names are used for documentation purposes, even if they are un-used
// in the interface's default implementation
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
    struct CallbackHandler final : public CDT::ICallbackHandler
    {
        void onAddVertexStart(
            const VertInd iV,
            const AddVertexType::Enum vertexType) override
        {
            ++counts[vertexType];
        }

        std::map<AddVertexType::Enum, std::size_t> counts;
    };
#pragma GCC diagnostic pop

    CallbackHandler callbackHandler;
    auto cdt = Triangulation<double>();
    cdt.setCallbackHandler(&callbackHandler);
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);
    const std::size_t vertsBefore = cdt.vertices.size();
    // area criterion: refinement has to insert circumcenters, and splits the
    // boundary segments they encroach on
    cdt.refineTriangles(VertInd(10000), RefinementCriterion::LargestArea, 1.0);

    REQUIRE(
        callbackHandler.counts[AddVertexType::UserInput] == vertices.size());
    REQUIRE(callbackHandler.counts[AddVertexType::FixedEdgeMidpoint] == 0);
    REQUIRE(callbackHandler.counts[AddVertexType::FixedEdgesIntersection] == 0);
    REQUIRE(callbackHandler.counts[AddVertexType::RefinementEdgeSplit] > 0);
    REQUIRE(callbackHandler.counts[AddVertexType::RefinementCircumcenter] > 0);
    // refinement reports every vertex it adds exactly once
    REQUIRE(
        callbackHandler.counts[AddVertexType::RefinementEdgeSplit] +
            callbackHandler.counts[AddVertexType::RefinementCircumcenter] ==
        cdt.vertices.size() - vertsBefore);
}

TEST_CASE("Callbacks test: refinement inserts no encroaching circumcenter")
{
    // Square with a square hole: the fixed edges are short enough that none of
    // them is ever both hidden behind another one and encroached, so every
    // encroachment has to be found. Refinement looks for them only around the
    // circumcenter instead of scanning all the fixed edges: a search that is
    // too narrow shows up here as a circumcenter inserted inside the diametral
    // circle of a fixed edge, which Ruppert's algorithm splits the edge for
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {10., 0.},
        {10., 10.},
        {0., 10.},
        {4., 4.},
        {6., 4.},
        {6., 6.},
        {4., 6.},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(0)},
        {VertInd(4), VertInd(5)},
        {VertInd(5), VertInd(6)},
        {VertInd(6), VertInd(7)},
        {VertInd(7), VertInd(4)},
    };

    struct CallbackHandler final : public CDT::ICallbackHandler
    {
        const Triangulation<double>* cdt = nullptr;
        std::size_t circumcenters = 0;
        std::size_t encroaching = 0;

        void onAddVertexStart(
            const VertInd iV,
            const AddVertexType::Enum vertexType) override
        {
            if(vertexType != AddVertexType::RefinementCircumcenter)
                return;
            ++circumcenters;
            const V2d<double>& v = cdt->vertices[iV];
            for(const Edge& e : cdt->fixedEdges)
            {
                const V2d<double>& start = cdt->vertices[e.v1()];
                const V2d<double>& end = cdt->vertices[e.v2()];
                // inside the diametral circle: the angle at v is obtuse
                if((start.x - v.x) * (end.x - v.x) +
                       (start.y - v.y) * (end.y - v.y) <
                   0.)
                {
                    ++encroaching;
                }
            }
        }
    };

    CallbackHandler callbackHandler;
    auto cdt = Triangulation<double>();
    cdt.setCallbackHandler(&callbackHandler);
    callbackHandler.cdt = &cdt;
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);
    auto toErase = cdt.collectOuterTrianglesAndHoles();
    // small enough to make refinement go a few triangles away from the
    // circumcenter's own triangle when looking for encroached edges
    cdt.refineTriangles(
        VertInd(20000), RefinementCriterion::LargestArea, 0.05, &toErase);

    REQUIRE(callbackHandler.circumcenters > std::size_t(0));
    REQUIRE(callbackHandler.encroaching == std::size_t(0));
}

TEST_CASE(
    "Callbacks test: no encroaching circumcenter when a split is given up on")
{
    // A bad triangle is re-visited only when splitting the edges its
    // circumcenter encroaches on consumed vertices: giving up on all of them
    // used to let the encroaching circumcenter through.
    // Giving up happens when rounding breaks down deep in a sharp corner: at
    // which angle depends on refinement order, so sweep the angles.
    const auto [vv, ee] =
        readInputFromFile<double>("inputs/refine-sharp-corners.txt");

    struct CallbackHandler final : public CDT::ICallbackHandler
    {
        const Triangulation<double>* cdt = nullptr;
        std::size_t circumcenters = 0;
        std::size_t encroaching = 0;

        void onAddVertexStart(
            const VertInd iV,
            const AddVertexType::Enum vertexType) override
        {
            if(vertexType != AddVertexType::RefinementCircumcenter)
                return;
            ++circumcenters;
            const V2d<double>& v = cdt->vertices[iV];
            for(const Edge& e : cdt->fixedEdges)
            {
                const V2d<double>& start = cdt->vertices[e.v1()];
                const V2d<double>& end = cdt->vertices[e.v2()];
                // inside the diametral circle: the angle at v is obtuse
                if((start.x - v.x) * (end.x - v.x) +
                       (start.y - v.y) * (end.y - v.y) <
                   0.)
                {
                    ++encroaching;
                }
            }
        }
    };

    std::size_t splitVertexInvalid = 0;
    for(int deg = 15; deg <= 30; ++deg)
    {
        CallbackHandler callbackHandler;
        auto cdt = Triangulation<double>(
            VertexInsertionOrder::Auto,
            IntersectingConstraintEdges::TryResolve,
            1e-6);
        cdt.setCallbackHandler(&callbackHandler);
        callbackHandler.cdt = &cdt;
        cdt.insertVertices(vv);
        cdt.insertEdges(ee);
        const auto unrefined = cdt.refineTriangles(
            VertInd(2000),
            RefinementCriterion::SmallestAngle,
            degToRad(double(deg)),
            nullptr,
            0.);
        splitVertexInvalid += unrefined.splitVertexInvalid;
        REQUIRE(callbackHandler.circumcenters > std::size_t(0));
        REQUIRE(callbackHandler.encroaching == std::size_t(0));
    }
    // the input is chosen so that splitting an encroached edge does give up
    REQUIRE(splitVertexInvalid > std::size_t(0));
}

#endif

TEST_CASE("KDtree regression (#200)")
{
    const auto target = V2d<double>(153.63, -30.09);
    const auto points = std::vector<V2d<double> >{
        V2d<double>(168.67, -122.39), // approx distance to target: 93.52
        V2d<double>(-25.12, 109.06),  // approx distance to target: 226.53
        V2d<double>(178.36, 40.75),   // approx distance to target: 75.03
        V2d<double>(161.07, 86.2),    // approx distance to target: 116.53
    };

    auto tree = KDTree::KDTree<double, 1, 32, 32>(
        V2d<double>(-180, -180), V2d<double>(180, 180));
    double min_distance = std::numeric_limits<double>::max();
    for(VertInd i(0); i < points.size(); ++i)
    {
        tree.insert(i, points);
        min_distance = std::min(min_distance, distance(target, points[i]));
    }

    const auto [matchVec, matchIdx] = tree.nearest(target, points);
    REQUIRE(min_distance == distance(target, points[matchIdx]));
}

TEST_CASE("KDtree nearest point query", "[KDTree]")
{
    using Coord = double;
    using Point = V2d<Coord>;

    std::vector<Point> points = {
        {0.0, 0.0}, {1.0, 1.0}, {2.0, 2.0}, {3.0, 3.0}};

    KDTree::KDTree<Coord, 1, 32, 32> tree;
    for(VertInd i(0); i < points.size(); ++i)
        tree.insert(i, points);

    SECTION("Exact match")
    {
        auto result = tree.nearest(Point{1.0, 1.0}, points);
        REQUIRE(result.second == 1);
        REQUIRE(result.first == Point{1.0, 1.0});
    }

    SECTION("Nearest to midpoint")
    {
        auto result = tree.nearest(Point{1.4, 1.4}, points);
        REQUIRE(result.second == 1); // Closest to point {1.0, 1.0}
    }

    SECTION("Nearest at the edge")
    {
        auto result = tree.nearest(Point{3.1, 3.1}, points);
        REQUIRE(result.second == 3); // Closest to point {3.0, 3.0}
    }
}

TEST_CASE("KDTree nearest stress test", "[KDTree]")
{
    constexpr size_t NumPoints = 100;
    constexpr size_t NumQueries = 1000;

    std::vector<V2d<double> > points;
    points.reserve(NumPoints);

    std::mt19937 rng(42); // deterministic
    std::uniform_real_distribution<double> dist(-1000.0, 1000.0);

    for(size_t i = 0; i < NumPoints; ++i)
        points.emplace_back(dist(rng), dist(rng));

    KDTree::KDTree<double, 8, 64, 64> tree;
    for(VertInd i(0); i < points.size(); ++i)
        tree.insert(i, points);

    for(size_t q = 0; q < NumQueries; ++q)
    {
        const V2d<double> target(dist(rng), dist(rng));
        const auto nearestIdx = tree.nearest(target, points).second;

        auto minDistSq = std::numeric_limits<double>::max();
        VertInd expectedIdx(0);

        for(VertInd i(0); i < points.size(); ++i)
        {
            const auto distSq = distanceSquared(points[i], target);
            if(distSq < minDistSq)
            {
                minDistSq = distSq;
                expectedIdx = i;
            }
        }
        REQUIRE(nearestIdx == expectedIdx);
    }
}

TEST_CASE("Regression test #204: inserting vertex on fixed edge", "")
{
    auto cdt = Triangulation<double>{};

    REQUIRE_NOTHROW(cdt.insertVertices(
        Vertices<double>{
            {
                {0., 0.},
                {2., 0.},
            },
        }));
    cdt.insertEdges(std::vector<Edge>{{VertInd(0), VertInd(1)}});

    REQUIRE_NOTHROW(cdt.insertVertices(
        Vertices<double>{
            {
                {1., 0.},
                {1., 2.},
            },
        }));
    cdt.insertEdges(
        std::vector<Edge>{
            {VertInd(2), VertInd(3)},
        });

    REQUIRE(CDT::verifyTopology(cdt));
    cdt.eraseSuperTriangle();
    REQUIRE(cdt.triangles.size() == std::size_t(2));
    REQUIRE(cdt.fixedEdges.size() == std::size_t(3));
    const Edge e01(VertInd(0), VertInd(1));
    const Edge e02(VertInd(0), VertInd(2));
    const Edge e12(VertInd(1), VertInd(2));
    REQUIRE(cdt.fixedEdges.count(e02));
    REQUIRE(cdt.fixedEdges.count(e12));
    REQUIRE(cdt.fixedEdges.count(Edge(VertInd(2), VertInd(3))));

    REQUIRE(cdt.pieceToOriginals.at(e02).size() == 1);
    REQUIRE(cdt.pieceToOriginals.at(e12).size() == 1);
    REQUIRE(cdt.pieceToOriginals.at(e02)[0] == e01);
    REQUIRE(cdt.pieceToOriginals.at(e12)[0] == e01);
}

TEST_CASE("Regression test #212: near-endpoint constraints intersection", "")
{
    // Near-degenerate constraint edges whose intersection point rounds onto an
    // existing vertex (see https://github.com/artem-ogre/CDT/issues/212)
    const std::vector<V2d<float> > vertices = {
        {-0.586449921f, -0.606724977f},
        {-0.591448665f, -0.546940088f},
        {-0.597282887f, -0.475633264f},
        {-0.591453075f, -0.546887279f},
        {-0.586451471f, -0.606724977f},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(4)},
        {VertInd(4), VertInd(0)},
    };
    SECTION("Zero min. distance to constraint edge: can not be resolved")
    {
        // previously corrupted the triangulation (out-of-bounds access),
        // now reported as an exception
        auto cdt = Triangulation<float>(
            VertexInsertionOrder::Auto,
            IntersectingConstraintEdges::TryResolve,
            0.0f);
        cdt.insertVertices(vertices);
        REQUIRE_THROWS_AS(cdt.insertEdges(edges), CDT::InvalidEdgeSplitVertex);
    }
    SECTION("Non-zero min. distance to constraint edge: resolved by snapping")
    {
        auto cdt = Triangulation<float>(
            VertexInsertionOrder::Auto,
            IntersectingConstraintEdges::TryResolve,
            1e-4f);
        cdt.insertVertices(vertices);
        REQUIRE_NOTHROW(cdt.insertEdges(edges));
        REQUIRE(CDT::verifyTopology(cdt));
    }
}

TEST_CASE("Regression test #211: near-degenerate constraints intersection", "")
{
    // Polygon whose constraint edges intersect at near-degenerate points; same
    // root cause as #212 (https://github.com/artem-ogre/CDT/issues/211).
    // Reproduces the reported case: with minDistToConstraintEdge = 5e-17 the
    // intersection can not be resolved and is now reported as an exception
    // instead of crashing.
    const auto in = readInputFromFile<double>("inputs/issue-211.txt");
    auto cdt = Triangulation<double>(
        VertexInsertionOrder::Auto,
        IntersectingConstraintEdges::TryResolve,
        5e-17);
    cdt.insertVertices(in.first);
    REQUIRE_THROWS_AS(cdt.insertEdges(in.second), CDT::InvalidEdgeSplitVertex);
}

TEST_CASE("Duplicated constraint edge with intersecting constraints", "")
{
    // Duplicated constraint edge (0, 3) combined with constraints that
    // genuinely intersect. Found by the fuzzing harness and minimized; every
    // vertex and edge is required to reproduce. Previously looped forever
    // while resolving the intersection, now reported as an exception.
    const std::vector<V2d<double> > vertices = {
        {6., -6.},
        {7., -4.},
        {8., -8.},
        {7., 5.},
        {0., 7.},
        {-1., 3.},
        {7., 1.},
        {-6., -6.},
    };
    const std::vector<Edge> edges = {
        {VertInd(2), VertInd(5)},
        {VertInd(1), VertInd(7)},
        {VertInd(4), VertInd(6)},
        {VertInd(0), VertInd(3)},
        {VertInd(0), VertInd(3)}, // duplicate
    };
    auto cdt = Triangulation<double>(
        VertexInsertionOrder::Auto,
        IntersectingConstraintEdges::TryResolve,
        0.0);
    cdt.insertVertices(vertices);
    REQUIRE_THROWS_AS(cdt.insertEdges(edges), CDT::InvalidEdgeSplitVertex);
}

TEST_CASE("DontCheck: constraint edge crossed by a later one is removed", "")
{
    // Constraint edge (1, 3) crosses the already inserted (0, 2). The crossed
    // edge used to stay in fixedEdges although it was no longer in the
    // triangulation: refinement then read out of bounds looking up its
    // triangles, and conforming re-inserted it.
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {3., 0.},
        {3., 2.},
        {0., 3.},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(2)},
        {VertInd(1), VertInd(3)},
    };
    const bool isConforming = GENERATE(false, true);
    auto cdt = Triangulation<double>(
        VertexInsertionOrder::AsProvided,
        IntersectingConstraintEdges::DontCheck,
        0.0);
    cdt.insertVertices(vertices);
    // super-triangle vertices come first
    const VertInd off = VertInd(cdt.vertices.size() - vertices.size());
    isConforming ? cdt.conformToEdges(edges) : cdt.insertEdges(edges);
    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE_FALSE(
        cdt.fixedEdges.count(Edge(VertInd(off + 0), VertInd(off + 2))));
    if(!isConforming)
        REQUIRE(cdt.fixedEdges.count(Edge(VertInd(off + 1), VertInd(off + 3))));
    const EdgeUSet triEdges = extractEdgesFromTriangles(cdt.triangles);
    for(const Edge& e : cdt.fixedEdges)
        REQUIRE(triEdges.count(e));
    REQUIRE_NOTHROW(cdt.refineTriangles(VertInd(10)));
    REQUIRE(CDT::verifyTopology(cdt));
}

TEST_CASE("Regression test #230: vertex near existing constraint edge", "")
{
    // Vertex 3 is 4e-17 inside hull edge (0, 1), within minDistToConstraintEdge:
    // the edge is split at it instead of keeping a zero-area triangle
    // (https://github.com/artem-ogre/CDT/issues/230)
    const auto in = readInputFromFile<double>("inputs/issue-230.txt");
    const bool isConforming = GENERATE(false, true);
    auto cdt = Triangulation<double>(
        VertexInsertionOrder::AsProvided,
        IntersectingConstraintEdges::NotAllowed,
        1e-3);
    cdt.insertVertices(in.first);
    isConforming ? cdt.conformToEdges(in.second) : cdt.insertEdges(in.second);
    cdt.eraseOuterTrianglesAndHoles();
    REQUIRE(cdt.triangles.size() == 3);
    REQUIRE(cdt.fixedEdges.count(Edge(VertInd(0), VertInd(3))));
    REQUIRE(cdt.fixedEdges.count(Edge(VertInd(1), VertInd(3))));
}

TEST_CASE("Regression test #235: no cluster of tiny refined triangles", "")
{
    // Triangle indices are re-used: a queued index of a replaced triangle used
    // to make its replacement jump the queue, refining in a cascade around the
    // newest vertex (https://github.com/artem-ogre/CDT/issues/235)
    const auto [vv, ee] = readInputFromFile<double>("inputs/issue-235.txt");
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    auto toErase = cdt.collectOuterTrianglesAndHoles();
    const double maxArea = 0.05;
    cdt.refineTriangles(
        VertInd(10000), RefinementCriterion::LargestArea, maxArea, &toErase);
    cdt.refineTriangles(
        VertInd(10000),
        RefinementCriterion::SmallestAngle,
        degToRad(30.),
        &toErase);
    cdt.finalizeTriangulation(toErase);
    REQUIRE(CDT::verifyTopology(cdt));

    double minArea = maxArea;
    for(std::size_t i = 0; i < cdt.triangles.size(); ++i)
    {
        const VerticesArr3& v = cdt.triangles[i].vertices;
        minArea = std::min(
            minArea,
            area(cdt.vertices[v[0]], cdt.vertices[v[1]], cdt.vertices[v[2]]));
    }
    // the cluster had triangles under maxArea / 18; now it's about maxArea / 5
    REQUIRE(minArea > maxArea / 10);
}

TEST_CASE("Regression test #237: rejected circumcenter splits no more edges", "")
{
    // A rejected circumcenter 1e-11 from an edge midpoint used to encroach
    // every piece at the split vertex: the piece was halved down to
    // minEdgeLength (https://github.com/artem-ogre/CDT/issues/237)
    const std::vector<V2d<double> > vertices = {
        {-1., -3.}, {10., 0.}, {10., 13.}, {0., 10.},
        {4., 4.},   {6., 4.},  {6., 6.},   {4., 6.},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(0)},
        {VertInd(4), VertInd(7)},
        {VertInd(7), VertInd(6)},
        {VertInd(6), VertInd(5)},
        {VertInd(5), VertInd(4)},
    };
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);
    auto toErase = cdt.collectOuterTrianglesAndHoles();
    const Unrefined unrefined = cdt.refineTriangles(
        VertInd(1000000), RefinementCriterion::LargestArea, 1e-3, &toErase);
    REQUIRE(unrefined.shortEdges == 0);
}

TEST_CASE("Vertex near existing edge but outside its diametral circle", "")
{
    // Vertex 2 is near edge (0, 1) and projects inside it, but is outside its
    // diametral circle. Splitting there would make (1, 2) longer than (0, 1)
    // and split it back at vertex 0, looping forever: the edge is kept.
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {1., 0.},
        {1e-7, 5e-4},
        {0.5, 1.},
        {-1., 1.},
    };
    const std::vector<Edge> edges = {{VertInd(0), VertInd(1)}};
    const bool isConforming = GENERATE(false, true);
    auto cdt = Triangulation<double>(
        VertexInsertionOrder::AsProvided,
        IntersectingConstraintEdges::NotAllowed,
        1e-3);
    cdt.insertVertices(vertices);
    isConforming ? cdt.conformToEdges(edges) : cdt.insertEdges(edges);
    cdt.eraseSuperTriangle();
    REQUIRE(cdt.fixedEdges.size() == 1);
    REQUIRE(cdt.fixedEdges.count(Edge(VertInd(0), VertInd(1))));
}

TEST_CASE("Ruppert refinement achieves the requested minimum angle", "")
{
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {100., 0.},
        {100., 1.},
        {0., 1.},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(0)},
    };
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);
    auto toErase = cdt.collectOuterTrianglesAndHoles();

    const double minAngle = degToRad(20.);
    const RefinementOrder::Enum order =
        GENERATE(RefinementOrder::FIFO, RefinementOrder::WorstFirst);
    cdt.refineTriangles(
        VertInd(10000),
        RefinementCriterion::SmallestAngle,
        minAngle,
        &toErase,
        1e-6,
        order);
    REQUIRE(cdt.findEncroachedFixedEdges().empty());
    cdt.finalizeTriangulation(toErase);

    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(cdt.triangles.size() > std::size_t(2));
    REQUIRE(
        cdt.findUnrefinedTriangles(RefinementCriterion::SmallestAngle, minAngle)
            .empty());
}

TEST_CASE("Worst-first refinement starts with the worst triangle", "")
{
    const std::vector<V2d<double> > vertices = {
        {1., 1.}, {0., 0.}, {2., 0.}, {1., -5.}};
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vertices);
    cdt.refineTriangles(
        VertInd(1),
        RefinementCriterion::LargestArea,
        0.5,
        nullptr,
        1e-6,
        RefinementOrder::WorstFirst);
    REQUIRE(
        cdt.vertices.back() ==
        circumcenter(vertices[1], vertices[2], vertices[3]));
}

TEST_CASE("Ruppert refinement with LargestArea criterion", "")
{
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {10., 0.},
        {10., 10.},
        {0., 10.},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(0)},
    };
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);
    auto toErase = cdt.collectOuterTrianglesAndHoles();

    const double maxArea = 1.0;
    cdt.refineTriangles(
        VertInd(10000), RefinementCriterion::LargestArea, maxArea, &toErase);
    REQUIRE(cdt.findEncroachedFixedEdges().empty());
    cdt.finalizeTriangulation(toErase);

    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(cdt.triangles.size() > std::size_t(2));
    REQUIRE(
        cdt.findUnrefinedTriangles(RefinementCriterion::LargestArea, maxArea)
            .empty());
}

TEST_CASE("Scanning a triangulation for the problems left unrefined", "")
{
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {10., 0.},
        {10., 10.},
        {0., 10.},
        {5., 0.5}, // encroaches on the bottom edge
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(0)},
    };
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);

    const double minAngle = degToRad(20.);
    REQUIRE(
        cdt.findEncroachedFixedEdges() ==
        EdgeVec{Edge(VertInd(3), VertInd(4))});
    REQUIRE(!cdt.findUnrefinedTriangles(
                    RefinementCriterion::SmallestAngle, minAngle)
                 .empty());

    auto toErase = cdt.collectOuterTrianglesAndHoles();
    cdt.refineTriangles(
        VertInd(10000), RefinementCriterion::SmallestAngle, minAngle, &toErase);

    REQUIRE(cdt.findEncroachedFixedEdges().empty());
    REQUIRE(
        cdt.findUnrefinedTriangles(RefinementCriterion::SmallestAngle, minAngle)
            .empty());
    // triangles can be scanned on a finalized triangulation as well
    cdt.finalizeTriangulation(toErase);
    REQUIRE(
        cdt.findUnrefinedTriangles(RefinementCriterion::SmallestAngle, minAngle)
            .empty());
}

TEST_CASE("Ruppert refinement with zero threshold is a no-op", "")
{
    // ported from test_zero_angle_limit in
    // https://github.com/Stoeoef/spade/blob/c8befc96bbbc1898a89cb19f9f3104a848936374/src/delaunay_core/refinement.rs
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {10., 0.},
        {10., 10.},
        {0., 10.},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(0)},
    };
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);
    const std::size_t vertsBefore = cdt.vertices.size();

    const auto unrefined = cdt.refineTriangles(
        VertInd(10000), RefinementCriterion::SmallestAngle, 0.);

    REQUIRE(unrefined.shortEdgeTriangles == std::size_t(0));
    REQUIRE(unrefined.circumcenterOutside == std::size_t(0));
    REQUIRE(unrefined.circumcenterOnVertex == std::size_t(0));
    REQUIRE(unrefined.sharpFixedCorner == std::size_t(0));
    REQUIRE(unrefined.shortEdges == std::size_t(0));
    REQUIRE(unrefined.splitVertexInvalid == std::size_t(0));
    REQUIRE(cdt.vertices.size() == vertsBefore);
}

TEST_CASE("Ruppert refinement respects the vertex budget", "")
{
    // ported from test_sharp_angle_refinement's use of
    // with_max_additional_vertices, same source as above
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {100., 0.},
        {100., 1.},
        {0., 1.},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(0)},
    };
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);
    const std::size_t vertsBefore = cdt.vertices.size();

    const VertInd budget(10);
    cdt.refineTriangles(
        budget, RefinementCriterion::SmallestAngle, degToRad(20.));

    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(cdt.vertices.size() <= vertsBefore + std::size_t(budget));
}

TEST_CASE(
    "Ruppert refinement aligns subsegments on matching concentric shells "
    "near an acute corner",
    "")
{
    // geometry style ported from the small-angle-complex tests in
    // https://github.com/JuliaGeometry/DelaunayTriangulation.jl/blob/55e4b8e7503fadffa0cdcfa15fa6e5219835d99b/test/refinement/refine.jl
    // and test_sharp_angle_refinement in
    // https://github.com/Stoeoef/spade/blob/c8befc96bbbc1898a89cb19f9f3104a848936374/src/delaunay_core/refinement.rs
    const double angle = degToRad(10.);
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {8., 0.},
        {4., 5.},
        {std::cos(angle), std::sin(angle)},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(0)},
    };
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);
    const std::size_t vertsBefore = cdt.vertices.size();

    const VertInd budget(100);
    const auto unrefined = cdt.refineTriangles(
        budget,
        RefinementCriterion::SmallestAngle,
        degToRad(20.),
        nullptr,
        0.05);
    // the sharp corner comes from the input: it can not be refined away
    REQUIRE(unrefined.sharpFixedCorner == std::size_t(1));
    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(cdt.vertices.size() < vertsBefore + std::size_t(budget));

    const VertInd corner(3);
    std::vector<double> subsegmentLengths;
    for(const Edge& e : cdt.fixedEdges)
    {
        if(e.v1() != corner && e.v2() != corner)
            continue;
        const VertInd other = e.v1() == corner ? e.v2() : e.v1();
        subsegmentLengths.push_back(
            distance(cdt.vertices[corner], cdt.vertices[other]));
    }
    REQUIRE(subsegmentLengths.size() == std::size_t(2));
    REQUIRE_THAT(
        subsegmentLengths[0],
        Catch::Matchers::WithinRel(subsegmentLengths[1], 1e-9));
}

TEST_CASE(
    "Ruppert refinement near close non-adjacent fixed edges terminates",
    "")
{
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {10., 0.},
        {0., 0.05},
        {10., 0.05},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(2), VertInd(3)},
    };

    SECTION("without minEdgeLength: converges within a small budget")
    {
        auto cdt = Triangulation<double>();
        cdt.insertVertices(vertices);
        cdt.insertEdges(edges);
        const std::size_t vertsBefore = cdt.vertices.size();
        const VertInd budget(500);
        const double minAngle = degToRad(20.);
        cdt.refineTriangles(
            budget, RefinementCriterion::SmallestAngle, minAngle);
        REQUIRE(CDT::verifyTopology(cdt));
        REQUIRE(cdt.vertices.size() < vertsBefore + std::size_t(budget));
        REQUIRE(cdt.findUnrefinedTriangles(
                       RefinementCriterion::SmallestAngle, minAngle)
                    .empty());
        REQUIRE(cdt.findEncroachedFixedEdges().empty());
    }
    SECTION("with minEdgeLength: converges well under budget")
    {
        auto cdt = Triangulation<double>();
        cdt.insertVertices(vertices);
        cdt.insertEdges(edges);
        cdt.refineTriangles(
            VertInd(5000),
            RefinementCriterion::SmallestAngle,
            degToRad(20.),
            nullptr,
            0.005);
        REQUIRE(CDT::verifyTopology(cdt));
        REQUIRE(cdt.vertices.size() < std::size_t(2000));
    }
    SECTION("triangles given up on because of minEdgeLength are reported")
    {
        auto cdt = Triangulation<double>();
        cdt.insertVertices(vertices);
        cdt.insertEdges(edges);
        const auto unrefined = cdt.refineTriangles(
            VertInd(5000),
            RefinementCriterion::SmallestAngle,
            degToRad(20.),
            nullptr,
            0.05);
        REQUIRE(unrefined.shortEdgeTriangles > std::size_t(0));
        REQUIRE(unrefined.circumcenterOutside == std::size_t(0));
        REQUIRE(unrefined.circumcenterOnVertex == std::size_t(0));
        REQUIRE(unrefined.splitVertexInvalid == std::size_t(0));
        // the triangles that were given up on are still there
        REQUIRE(!cdt.findUnrefinedTriangles(
                        RefinementCriterion::SmallestAngle, degToRad(20.))
                     .empty());
    }
}

TEST_CASE(
    "Ruppert refinement does not insert a circumcenter that encroaches "
    "on fixed edges",
    "")
{
    // A circumcenter encroaching on fixed edges used to be inserted anyway
    // once splitting those edges produced no new bad triangles. Refining the
    // same geometry then took about twice as many vertices.
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {100., 0.},
        {100., 1.},
        {0., 1.},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(0)},
    };
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);
    const std::size_t vertsBefore = cdt.vertices.size();

    const double minAngle = degToRad(20.);
    cdt.refineTriangles(
        VertInd(10000), RefinementCriterion::SmallestAngle, minAngle);

    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(cdt.vertices.size() < vertsBefore + std::size_t(150));
    REQUIRE(
        cdt.findUnrefinedTriangles(RefinementCriterion::SmallestAngle, minAngle)
            .empty());
    REQUIRE(cdt.findEncroachedFixedEdges().empty());
}

TEST_CASE(
    "Ruppert refinement rejects an invalid encroached-edge split vertex",
    "")
{
    // Splitting an encroached edge used to skip the isEdgeSplitVertexValid
    // check: the rounded split point landed outside both triangles sharing the
    // edge, silently corrupting neighbor links (assert in debug, hang in
    // release). Topology stayed symmetric, so verifyTopology could not see it.
    const std::vector<V2d<double> > vertices = {
        {7.6, 2.2},
        {2., 1.2},
        {3.4, 0.4},
        {1.4, 1.4},
        {6.6, 6.2},
        {3.8, 0.2},
        {0.6, 5.8},
        {2.8, 4.},
        {3.6, 7.4},
        {4.6, 4.8},
        {1., 2.8},
    };
    const std::vector<Edge> edges = {
        {VertInd(4), VertInd(7)},
        {VertInd(0), VertInd(5)},
        {VertInd(3), VertInd(6)},
        {VertInd(1), VertInd(8)},
        {VertInd(1), VertInd(5)},
        {VertInd(3), VertInd(5)},
        {VertInd(2), VertInd(4)},
        {VertInd(8), VertInd(10)},
        {VertInd(0), VertInd(2)},
        {VertInd(2), VertInd(5)},
    };
    auto cdt = Triangulation<double>(
        VertexInsertionOrder::Auto,
        IntersectingConstraintEdges::TryResolve,
        1e-8);
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);
    REQUIRE(CDT::verifyTopology(cdt));
    const auto unrefined = cdt.refineTriangles(
        VertInd(300),
        RefinementCriterion::SmallestAngle,
        degToRad(25.),
        nullptr,
        1e-6);
    REQUIRE(unrefined.splitVertexInvalid > std::size_t(0));
    // an invalid split is rejected before anything is modified: the edge is
    // left alone and the triangulation stays valid and usable
    REQUIRE(CDT::verifyTopology(cdt));
}

TEST_CASE(
    "Ruppert refinement of double-hanging edges places every split vertex",
    "")
{
    // used to give up on 82 splits, all blocked by a flat triangle
    const auto [vv, ee] =
        readInputFromFile<double>("inputs/issue-142-double-hanging-edge.txt");
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    const std::size_t vertsBefore = cdt.vertices.size();

    const auto unrefined = cdt.refineTriangles(
        VertInd(10000), RefinementCriterion::SmallestAngle, degToRad(20.));

    REQUIRE(unrefined.splitVertexInvalid == std::size_t(0));
    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(CDT::verifyWinding(cdt));
    REQUIRE(cdt.vertices.size() > vertsBefore);
    REQUIRE_NOTHROW(cdt.eraseOuterTrianglesAndHoles());
    REQUIRE(CDT::verifyTopology(cdt));
}

/// Count triangles made of two pieces of one input edge: those are flat
static std::size_t countFlatTriangles(const Triangulation<double>& cdt)
{
    const auto originalOf = [&cdt](const Edge& e) {
        const auto it = cdt.pieceToOriginals.find(e);
        return it == cdt.pieceToOriginals.end() ? e : it->second.front();
    };
    std::size_t count = 0;
    for(const auto& t : cdt.triangles)
    {
        for(Index i(0); i < Index(3); ++i)
        {
            const Edge e1(t.vertices[i], t.vertices[ccw(i)]);
            const Edge e2(t.vertices[i], t.vertices[cw(i)]);
            if(cdt.fixedEdges.count(e1) && cdt.fixedEdges.count(e2) &&
               originalOf(e1) == originalOf(e2))
            {
                ++count;
            }
        }
    }
    return count;
}

TEST_CASE("Ruppert refinement makes no triangle out of one input edge", "")
{
    // A flip used to close two pieces of one input edge into a triangle of
    // ~1e-13 area, which then blocked splitting those pieces any further:
    // the next split vertex fell outside the flattened quadrilateral.
    const auto fileName = GENERATE(
        "inputs/Hanging2.txt", "inputs/refine-encroaching-circumcenter.txt");
    CAPTURE(fileName);
    const auto [vv, ee] = readInputFromFile<double>(fileName);
    auto cdt = Triangulation<double>(
        VertexInsertionOrder::Auto,
        IntersectingConstraintEdges::TryResolve,
        1e-6);
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    const auto unrefined = cdt.refineTriangles(
        VertInd(2000), RefinementCriterion::SmallestAngle, degToRad(20.));

    REQUIRE(countFlatTriangles(cdt) == std::size_t(0));
    REQUIRE(unrefined.splitVertexInvalid == std::size_t(0));
    REQUIRE(cdt.findEncroachedFixedEdges().empty());
    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(CDT::verifyWinding(cdt));
}

TEST_CASE("Ruppert refinement skips a circumcenter that lands on a vertex", "")
{
    // A sharp corner with no minEdgeLength keeps refining until a rounded
    // circumcenter falls exactly onto an existing vertex, which inserting
    // would duplicate. At which angle depends on refinement order, so sweep
    // the angles.
    const auto [vv, ee] =
        readInputFromFile<double>("inputs/refine-sharp-corners.txt");
    std::size_t circumcenterOnVertex = 0;
    for(int deg = 15; deg <= 30; ++deg)
    {
        auto cdt = Triangulation<double>(
            VertexInsertionOrder::Auto,
            IntersectingConstraintEdges::TryResolve,
            1e-9);
        cdt.insertVertices(vv);
        cdt.insertEdges(ee);
        const auto unrefined = cdt.refineTriangles(
            VertInd(2000),
            RefinementCriterion::SmallestAngle,
            degToRad(double(deg)),
            nullptr,
            0.);
        circumcenterOnVertex += unrefined.circumcenterOnVertex;
        REQUIRE(CDT::verifyTopology(cdt));
        REQUIRE(CDT::verifyWinding(cdt));
    }
    REQUIRE(circumcenterOnVertex > std::size_t(0));
}

TEST_CASE(
    "Ruppert refinement combined with erasing outer triangles and holes",
    "")
{
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {10., 0.},
        {10., 10.},
        {0., 10.},
        {4., 4.},
        {6., 4.},
        {6., 6.},
        {4., 6.},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(0)},
        {VertInd(4), VertInd(5)},
        {VertInd(5), VertInd(6)},
        {VertInd(6), VertInd(7)},
        {VertInd(7), VertInd(4)},
    };
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);
    auto toErase = cdt.collectOuterTrianglesAndHoles();
    REQUIRE(toErase.size() > std::size_t(0));

    const double minAngle = degToRad(20.);
    cdt.refineTriangles(
        VertInd(5000), RefinementCriterion::SmallestAngle, minAngle, &toErase);

    // erasure marks must be propagated onto new triangles created above
    for(TriInd iT(0); iT < TriInd(cdt.triangles.size()); ++iT)
    {
        if(touchesSuperTriangle(cdt.triangles[iT]))
        {
            REQUIRE(toErase.count(iT));
        }
    }
    REQUIRE(toErase == cdt.collectOuterTrianglesAndHoles());

    REQUIRE(cdt.findEncroachedFixedEdges().empty());
    cdt.finalizeTriangulation(toErase);

    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(
        cdt.findUnrefinedTriangles(RefinementCriterion::SmallestAngle, minAngle)
            .empty());
}

TEST_CASE("Ruppert refinement combined with erasing the super-triangle", "")
{
    // Erasure marks survive refinement because edge flips never cross a fixed
    // edge, so a triangle can not move between the marked and the unmarked
    // side. That only holds when the marked set is bounded by fixed edges:
    // collectSuperTriangle's is bounded by "touches a super-triangle vertex"
    // instead, and a flip can make a marked triangle stop touching it.
    const auto [vv, ee] = readInputFromFile<double>(
        "inputs/refine-super-triangle-erase-marks.txt");
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    auto toErase = cdt.collectSuperTriangle();

    cdt.refineTriangles(
        VertInd(400),
        RefinementCriterion::SmallestAngle,
        degToRad(25.),
        &toErase);

    // no real triangle may be left marked for erasure, and no triangle that
    // came to touch the super-triangle may be left unmarked
    REQUIRE(toErase == cdt.collectSuperTriangle());

    const std::size_t nKept = cdt.triangles.size() - toErase.size();
    cdt.finalizeTriangulation(toErase);
    REQUIRE(cdt.triangles.size() == nKept);
    REQUIRE(CDT::verifyTopology(cdt));
    REQUIRE(CDT::verifyWinding(cdt));
}

// splitting a small-angle corner repeatedly leaves sliver triangles: the
// quadrilateral being re-triangulated goes non-convex and split vertices
// rounded off their edge used to be accepted there
template <typename T>
static Triangulation<T>
smallAngleCorner(const V2d<T>& corner, const V2d<T>& a, const V2d<T>& b)
{
    Triangulation<T> cdt;
    cdt.insertVertices(std::vector<V2d<T> >{corner, a, b});
    cdt.insertEdges(
        std::vector<Edge>{
            Edge(VertInd(0), VertInd(1)), Edge(VertInd(0), VertInd(2))});
    return cdt;
}

TEST_CASE("Refinement edge split does not create a degenerate triangle", "")
{
    auto cdt = smallAngleCorner<double>({2., 8.}, {12., 11.}, {12., 10.});
    // the collapsed triangle is flipped away again: only circumcenter's assert
    // catches this one in a release build
    cdt.refineTriangles(
        VertInd(10000), RefinementCriterion::SmallestAngle, degToRad(25.));
    REQUIRE(CDT::verifyWinding(cdt));
    REQUIRE(CDT::verifyTopology(cdt));
}

TEMPLATE_LIST_TEST_CASE(
    "Refinement edge split does not invert a triangle",
    "",
    CoordTypes)
{
    typedef TestType T;
    const auto minAngleDegrees = GENERATE(T(15), T(20), T(25), T(30));
    auto cdt = smallAngleCorner<T>(
        {T(111), T(344)}, {T(157), T(282)}, {T(151), T(306)});
    cdt.refineTriangles(
        VertInd(10000),
        RefinementCriterion::SmallestAngle,
        degToRad(minAngleDegrees));
    REQUIRE(CDT::verifyWinding(cdt));
    REQUIRE(CDT::verifyTopology(cdt));
}

TEST_CASE("Finalized triangulation rejects erasing, collecting, refining", "")
{
    const std::vector<V2d<double> > vertices = {
        {0., 0.},
        {10., 0.},
        {10., 10.},
        {0., 10.},
    };
    const std::vector<Edge> edges = {
        {VertInd(0), VertInd(1)},
        {VertInd(1), VertInd(2)},
        {VertInd(2), VertInd(3)},
        {VertInd(3), VertInd(0)},
    };
    auto cdt = Triangulation<double>();
    cdt.insertVertices(vertices);
    cdt.insertEdges(edges);
    cdt.eraseOuterTrianglesAndHoles();
    REQUIRE(cdt.isFinalized());

    // re-finalizing would erase real vertices and shift indices again
    REQUIRE_THROWS_AS(cdt.finalizeTriangulation(TriIndUSet()), FinalizedError);
    REQUIRE_THROWS_AS(cdt.eraseOuterTriangles(), FinalizedError);
    REQUIRE_THROWS_AS(cdt.eraseOuterTrianglesAndHoles(), FinalizedError);
    REQUIRE_THROWS_AS(cdt.collectSuperTriangle(), FinalizedError);
    REQUIRE_THROWS_AS(cdt.collectOuterTriangles(), FinalizedError);
    REQUIRE_THROWS_AS(cdt.collectOuterTrianglesAndHoles(), FinalizedError);
    REQUIRE_THROWS_AS(cdt.calculateTriangleDepths(), FinalizedError);
    REQUIRE_THROWS_AS(cdt.refineTriangles(VertInd(100)), FinalizedError);
    REQUIRE_THROWS_AS(cdt.findEncroachedFixedEdges(), FinalizedError);

    REQUIRE(cdt.vertices.size() == std::size_t(4));
    REQUIRE(CDT::verifyTopology(cdt));
}

TEST_CASE(
    "Ruppert refinement on a real-world coastline dataset: ground truth",
    "")
{
    const auto [vv, ee] =
        readInputFromFile<double>("inputs/Constrained Sweden.txt");
    auto cdt = Triangulation<double>(
        VertexInsertionOrder::Auto,
        IntersectingConstraintEdges::TryResolve,
        1e-6);
    cdt.insertVertices(vv);
    cdt.insertEdges(ee);
    auto toErase = cdt.collectOuterTrianglesAndHoles();
    cdt.refineTriangles(
        VertInd(2000),
        RefinementCriterion::SmallestAngle,
        degToRad(20.),
        &toErase,
        1e-4);
    cdt.finalizeTriangulation(toErase);
    REQUIRE(CDT::verifyTopology(cdt));

    const auto outFile = "expected/Constrained Sweden__refined.txt";
    if(updateFiles)
        topologyToFile(outFile, cdt);
    else
        REQUIRE(topologyString(cdt) == topologyString(outFile));
}
