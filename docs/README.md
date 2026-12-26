<picture><source media="(prefers-color-scheme: dark)" srcset="./images/CDT_logo-dark.svg"><img src="./images/CDT_logo.svg" alt="CDT Logo" style='height: 100%; width: 100%; max-height: 250px; object-fit: contain'/></picture>

## What is CDT

CDT is a C++ library for generating and refining constraint or conforming Delaunay triangulations.
- **open-source:** permissively-licensed under Mozilla Public License (MPL) 2.0
- **cross-platform:** tested on Windows, Linux (Ubuntu), and macOS; tested architectures: `x64` and `arm64`
- **portable:** backwards-compatible with C++98
- **bloat-free:** no external dependencies by default
- **flexible:** can be consumed as a header-only or as a compiled library
- **performant:** continuously profiled, measured, and optimized
- **numerically robust:** triangulation algorithms rely on robust geometric predicates

***If CDT helped you please consider adding a star on [GitHub](https://github.com/artem-ogre/CDT). This means a lot to the authors*** 🤩

<a name="table-of-contents"></a>

## Table of Contents

- [What is CDT](#what-is-cdt)
- [Table of Contents](#table-of-contents)
- [What can CDT do?](#what-can-cdt-do)
- [Properly Handling the Corner-Cases](#properly-handling-the-corner-cases)
- [Refinement](#refinement)
- [Online Documentation](#online-documentation)
- [Algorithm](#algorithm)
- [Implementation Details](#implementation-details)
- [Adding CDT to your C++ project Using a Package Manager](#adding-withpackage-manager)
- [Installation/Building](#installationbuilding)
- [Where to find CDT API](#api)
- [Code Examples](#code-examples)
    - Delaunay triangulation without constraints (triangulated convex-hull)
    - Constrained Delaunay triangulation (auto-detected boundaries and holes)
    - Conforming Delaunay triangulation
    - Refinement
    - Resolve edge intersections by adding new points and splitting edges
    - Custom point/edge type
    - Callbacks
- [Error handling](#error-handling)
- [Official Python bindings](#python-bindings)
- [Unofficial bindings](#unofficial-bindings)
- [Contributors](#contributors)
- [Contributing](#contributing)
- [License](#license)
- [Example Gallery](#example-gallery)
- [Bibliography](#bibliography)

<a name="what-can-cdt-do"></a>

## What can CDT do?
<p align="center"><picture><source media="(max-width: 600px) and (prefers-color-scheme: dark)" srcset="./images/show-case-phone-dark.svg"><source media="(max-width: 600px)" srcset="./images/show-case-phone.svg"><source media="(prefers-color-scheme: dark)" srcset="./images/show-case-dark.svg"><img src="./images/show-case.svg" alt="CDT show-case: constrained and conforming triangulations, convex hulls, automatically removing holes, refinement" width="1675"/></picture></p>

- Constrained Delaunay Triangulations: force edges into Delaunay triangulation
- Conforming Delaunay Triangulations: add new points into Delaunay triangulation until the edge is present in triangulation
- Refinement: add new points until triangles fulfill a minimum-angle or maximum-area criterion
- Convex-hulls
- Automatically finding and removing holes

<a name="properly-handling-the-corner-cases"></a>

## Properly Handling the Corner-Cases
<p align="center"><picture><source media="(max-width: 600px) and (prefers-color-scheme: dark)" srcset="./images/corner-cases-phone-dark.svg"><source media="(max-width: 600px)" srcset="./images/corner-cases-phone.svg"><source media="(prefers-color-scheme: dark)" srcset="./images/corner-cases-dark.svg"><img src="./images/corner-cases.svg" alt="CDT supported corner cases: points on edges, overlapping edges, resolving edge intersections" width="1054"/></picture></p>

- Points exactly on the edges
- Exactly overlapping edges
- Resolving intersecting edges by adding points at the intersections (with `CDT::IntersectingConstraintEdges::TryResolve`)

<a name="refinement"></a>

## Refinement
<p align="center"><picture><source media="(max-width: 600px) and (prefers-color-scheme: dark)" srcset="./images/refinement-phone-dark.svg"><source media="(max-width: 600px)" srcset="./images/refinement-phone.svg"><source media="(prefers-color-scheme: dark)" srcset="./images/refinement-dark.svg"><img src="./images/refinement.svg" alt="CDT refinement: minimum angle and maximum triangle area criteria" width="787"/></picture></p>

`CDT::Triangulation::refineTriangles` improves the shape of the triangles by inserting new points (Steiner points).

- Two criteria are supported with `CDT::RefinementCriterion`:
    - `SmallestAngle`: smallest angle of a triangle must be at least the threshold (in radians, use `CDT::degToRad`)
    - `LargestArea`: area of a triangle must be at most the threshold
- Two orders of refining the triangles are supported with `CDT::RefinementOrder`:
    - `FIFO`: triangles are refined in the order they are found (default). Faster.
    - `WorstFirst`: worst triangles are refined first. Higher quality refinement with fewer triangles.
- A custom queue of triangles to refine can be used with the `CDT::Triangulation::refineTriangles` template overload: `CDT::FifoQueue` or `std::priority_queue` of `(badness, triangle, its vertices)` tuples.
- Constraint edges are conformed to: an edge that is encroached by a nearby point is split. New points are never inserted across an input boundary.
- Refinement stops when the budget of inserted vertices `maxVerticesToInsert` is used up. Edges and triangles that are already shorter than `minEdgeLength` are not split any further.
- Refinement must be done before the triangulation is finalized with one of the `erase` methods. To refine only the triangles that are kept, collect a mask of the triangles to remove first (`CDT::Triangulation::collectSuperTriangle`, `CDT::Triangulation::collectOuterTriangles`, `CDT::Triangulation::collectOuterTrianglesAndHoles`), pass them to `CDT::Triangulation::refineTriangles`, and remove them afterwards with `CDT::Triangulation::finalizeTriangulation`.

**Limits of refinement**

<p align="center"><picture><source media="(max-width: 600px) and (prefers-color-scheme: dark)" srcset="./images/refinement-limits-phone-dark.svg"><source media="(max-width: 600px)" srcset="./images/refinement-limits-phone.svg"><source media="(prefers-color-scheme: dark)" srcset="./images/refinement-limits-dark.svg"><img src="./images/refinement-limits.svg" alt="Sharp corner of the input that refinement can not improve" width="512"/></picture></p>

Some places can not be refined: e.g., a sharp angle between two constraint edges comes from the input and can not be made any larger.
- `CDT::Triangulation::refineTriangles` returns `CDT::Unrefined` with the counts of the refinements that could not be performed
- `CDT::Triangulation::findUnrefinedTriangles` and `CDT::Triangulation::findEncroachedFixedEdges` locate such places in the resulting triangulation


<a name="online-documentation"></a>

## Online Documentation
[**Latest online documentation**](https://artem-ogre.github.io/CDT/) (automatically generated with Doxygen).

<a name="algorithm"></a>

## Algorithm

- Implementation closely follows incremental construction algorithm by Anglada <a href="#[1]">[1]</a>.
- During the legalization, the cases
when at least one vertex belongs to super-triangle are resolved using an approach as described in Žalik et al. <a href="#[2]">[2]</a>.
- For finding a triangle that contains inserted point remembering randomized triangle walk is used <a href="#[3]">[3]</a>. Each walk starts from the previously inserted vertex.
- Vertices are inserted in randomized rounds, each 8x larger than the previous one, and every round is sorted along the Hilbert curve: biased randomized insertion order (BRIO) <a href="#[4]">[4]</a>. Randomization avoids worst-case scenarios; the Hilbert order keeps consecutive vertices close, so walks are short.
- Refinement closely follows Ruppert's Delaunay refinement algorithm <a href="#[5]">[5]</a>. Encroached constraint edges are split before a circumcenter is inserted. At input corners with a small angle the edges are split on concentric shells (powers of two) so that refinement terminates.

**Pre-conditions:**
- No duplicated points (use provided functions for removing duplicate points and re-mapping edges)
- No two constraint edges intersect each other (overlapping boundaries are allowed)

**Post-conditions:**
- Triangles have counter-clockwise (CCW) winding in a 2D coordinate system where X-axis points right and Y-axis points up.

<a name="implementation-details"></a>

## Implementation Details

- Supports three ways of removing outer triangles:
    - `CDT::Triangulation::eraseSuperTriangle`: produce a convex-hull
    - `CDT::Triangulation::eraseOuterTriangles`: remove all outer triangles until a boundary defined by constraint edges
    - `CDT::Triangulation::eraseOuterTrianglesAndHoles`: remove outer triangles and automatically detected holes. Starts from super-triangle and traverses triangles until outer boundary. Triangles outside outer boundary will be removed. Then traversal continues until next boundary. Triangles between two boundaries will be kept. Traversal to next boundary continues (this time removing triangles). Stops when all triangles are traversed.
- Supports [overlapping boundaries](#overlapping-boundaries-example)

- Removing duplicate points and re-mapping constraint edges can be done using functions: `CDT::RemoveDuplicatesAndRemapEdges`, `CDT::RemoveDuplicates`,  `CDT::RemapEdges`

- Uses William C. Lenthe's implementation of robust orientation and in-circle geometric predicates: [github.com/wlenthe/GeometricPredicates](https://github.com/wlenthe/GeometricPredicates)

- On old compilers without C++11 support Boost is used as a fall back for missing C++11 standard library features.

- A demonstrator tool is included: requires Qt for GUI. When running demo-tool **make sure** that working directory contains files from 'data' folder.


<a name="adding-withpackage-manager"></a>

## Adding CDT to your C++ project Using a Package Manager

### vcpkg
CDT port is [available](https://github.com/microsoft/vcpkg/tree/master/ports/cdt) in Microsoft's [vcpkg](https://github.com/microsoft/vcpkg).

### Conan
CDT is not in the conan-center but there's a `conanfile.py` recipe provided (in this repo).
Note that it might need small adjustments like changing boost version to fit your needs.

### spack
A [recipe](https://packages.spack.io/package.html?name=cdt) for CDT is available in [spack](https://spack.io).

<a name="installationbuilding"></a>

## Installation/Building

CDT uses modern CMake and should *just work* out of the box without any surprises. The are many ways to consume CDT:
- copy headers and use as a header-only library
- add to CMake project directly with `add_subdirectory`
- pre-build and add to CMake project as a dependency with `find_package`
- consume as a Conan package

**CMake options**

| Option                        | Default value | Description                                                                                    |
|-------------------------------| :-----------: |:-----------------------------------------------------------------------------------------------|
| `CDT_USE_64_BIT_INDEX_TYPE`   |      `OFF`      | Use 64bits to store vertex/triangle index types. Otherwise 32bits are used (up to 4.2bn items) |
| `CDT_USE_AS_COMPILED_LIBRARY` |      `OFF`      | Instantiate templates for float and double and compiled into a library                         |
| `CDT_DISABLE_EXCEPTIONS`      |      `OFF`      | Disables exceptions: instead of throwing the library will call `std::terminate`                |
| `CDT_ENABLE_CALLBACK_HANDLER` |      `OFF`      | If enabled it is possible to provide a callback handler to the triangulation                   |
| `CDT_ENSURE_PRECISE_MATH_IN_CONSTRUCTIONS` | `OFF` | Disables fast-math and floating-point contraction in constructions too, not only in predicates. See [Floating-point compiler options](#floating-point-options) |

<a name="floating-point-options"></a>

**Floating-point compiler options**

CDT uses exact adaptive predicates (orientation, in-circle tests) which require strict IEEE-754 math.
Options like `-ffast-math`, `/fp:fast` or `-ffp-contract=fast` can break them.
Fast-math and floating-point contraction are therefore always disabled in the predicates.
`-ffast-math` also sets a process-wide hardware mode that flushes subnormal numbers to zero.
The predicates cannot disable this mode, so subnormal coordinates reach them as zero.
`float` reaches the subnormal range much sooner than `double`.
Another way inexact math can affect topology is by changing positions of constructed newly inserted vertices (e.g., at edges intersection).
Opt-into exact math with `CDT_ENSURE_PRECISE_MATH_IN_CONSTRUCTIONS`, this will also ensure that 'golden' file-based tests pass.

**Adding to CMake project directly**

Can be done with [`add_subdirectory`](https://cmake.org/cmake/help/latest/command/add_subdirectory.html) command (e.g., see CDT visualizer's CMakeLists.txt).
```Cmake
# add CDT as subdirectory to CMake project
add_subdirectory(../CDT CDT)
```
**Adding to non-CMake project directly**

To use as **header-only** copy headers from `CDT/include`

To use as a **compiled library** define `CDT_USE_AS_COMPILED_LIBRARY` and compile `CDT.cpp`

**Consume pre-build CDT in CMake project with [find_package](https://cmake.org/cmake/help/latest/command/find_package.html)**

CDT provides package config files that can be included by other projects to find and use it.

```bash
# from CDT folder
mkdir build && cd build
# configure with desired CMake flags
cmake -DCDT_USE_AS_COMPILED_LIBRARY=ON ..
# build and install
cmake --build . && cmake --install .
```

```CMake
# In consuming CMakeLists.txt
find_package(CDT REQUIRED CONFIG)
```

<a name="api"></a>

## Where to find CDT API

Public API is provided in two places:
- `CDT::Triangulation` class is used for performing constrained Delaunay triangulations.
- Free functions in `CDT.h` provide some additional functionality for removing duplicates, re-mapping edges and triangle depth-peeling


<a name="code-examples"></a>

## Code Examples

ℹ️ For more up-to-date code examples please see CDT tests in [`cdt.test.cpp`](../CDT/tests/cdt.test.cpp).

<a name="example-delaunay-triangulation"></a>

**Delaunay triangulation without constraints (triangulated convex-hull)**

<p align="center"><picture><source media="(prefers-color-scheme: dark)" srcset="./images/LakeSuperior-dark.svg"><img src="./images/LakeSuperior.svg" alt="Example of a triangulated convex hull" width="330"/></picture></p>

```cpp
#include "CDT.h"
CDT::Triangulation<double> cdt;
cdt.insertVertices(/* points */);
cdt.eraseSuperTriangle();
/* access triangles */ = cdt.triangles;
/* access vertices */ = cdt.vertices;
/* calculate boundary (fixed) edges */ = cdt.calculateFixedEdges();
/* calculate all edges (on demand) */ = CDT::extractEdgesFromTriangles(cdt.triangles);
```

**Constrained Delaunay triangulation (auto-detected boundaries and holes)**

<p align="center"><picture><source media="(prefers-color-scheme: dark)" srcset="./images/A-dark.svg"><img src="./images/A.svg" alt="Example of a triangulation with constrained boundaries and auto-detected holes" width="370"/></picture></p>

```cpp
// ... same as above
cdt.insertVertices(/* points */);
cdt.insertEdges(/* boundary edges */);
cdt.eraseOuterTrianglesAndHoles();
/* access triangles */ = cdt.triangles;
/* access vertices */ = cdt.vertices;
/* calculate boundary (fixed) edges */ = cdt.calculateFixedEdges();
/* calculate all edges (on demand) */ = CDT::extractEdgesFromTriangles(cdt.triangles);
```

**Constraining an inner polygon that is not a hole**

If an inner polygon is not supposed to be a hole, insert its edges twice. This flips the inside/outside state two times when crossing the polygon: the second flip cancels the first.

<p align="center"><picture><source media="(prefers-color-scheme: dark)" srcset="./images/inner-polygon-dark.svg"><img src="./images/inner-polygon.svg" alt="Star inside a polygon: a hole when its edges are added once, kept when added twice" width="370"/></picture></p>

```cpp
cdt.insertEdges(/* outer edges */);
cdt.insertEdges(/* inner edges */);
cdt.insertEdges(/* inner edges */); // second time: not a hole
cdt.eraseOuterTrianglesAndHoles();
```

**Conforming Delaunay triangulation**

Use `CDT::Triangulation::conformToEdges` instead of `CDT::Triangulation::insertEdges`

**Refinement**

<p align="center"><picture><source media="(prefers-color-scheme: dark)" srcset="./images/A_refined-dark.svg"><img src="./images/A_refined.svg" alt="Example of a refined triangulation" width="370"/></picture></p>

```cpp
// ... same as above
cdt.insertVertices(/* points */);
cdt.insertEdges(/* boundary edges */);
// collect the triangles to remove first so that they are not refined
std::vector<bool> toErase = cdt.collectOuterTrianglesAndHoles();
CDT::Unrefined unrefined = cdt.refineTriangles(
    /* max. Steiner vertices */ CDT::VertInd(10000),
    CDT::RefinementCriterion::SmallestAngle,
    CDT::degToRad(20.),
    &toErase);
cdt.finalizeTriangulation(toErase);
```

**Resolve edge intersections by adding new points and splitting edges**

Pass `CDT::IntersectingConstraintEdges::TryResolve` to `CDT::Triangulation` constructor.

Resolving is not always possible for nearly-degenerate intersections (e.g. an intersection right next to an edge's endpoint): in such cases `CDT::InvalidEdgeSplitVertex` is thrown.

**Custom point/edge type**

```cpp
struct CustomPoint2D
{
    double data[2];
};

struct CustomEdge
{
    std::pair<std::size_t, std::size_t> vertices;
};

// containers other than std::vector will work too
std::vector<CustomPoint2D> points = /*...*/; 
std::vector<CustomEdge> edges = /*...*/;
CDT::Triangulation<double> cdt;
cdt.insertVertices(
    points.begin(),
    points.end(),
    [](const CustomPoint2D& p){ return p.data[0]; },
    [](const CustomPoint2D& p){ return p.data[1]; }
);
cdt.insertEdges(
    edges.begin(),
    edges.end(),
    [](const CustomEdge& e){ return e.vertices.first; },
    [](const CustomEdge& e){ return e.vertices.second; }
);
```

**Callbacks**

For advanced usage and deep integration with custom algorithms CDT allows to register user callbacks for important events.
For example it is possible to do progress reporting or abort triangulation.

⚠️ Callbacks need to be enabled with `CDT_ENABLE_CALLBACK_HANDLER`.

User needs to implement callback handler by deriving from `CDT::ICallbackHandler` and register it with `CDT::Triangulation::setCallbackHandler`.
See [`cdt.test.cpp`](../CDT/tests/cdt.test.cpp) for usage examples.

<a name="error-handling"></a>

## Error handling

CDT reports errors by throwing exceptions. All of them derive from `CDT::Error` (itself a `std::runtime_error`) and carry a message and the source location they were thrown from.

| Exception | Thrown by | When                                                                                                                                                                                                  |
|-----------|-----------|-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| `CDT::FinalizedError` | `insertVertices`, `insertEdges`, `conformToEdges`, `refineTriangles`, `findEncroachedFixedEdges`, `collect...` and `erase...` methods | triangulation was already finalized with one of the `erase` methods                                                                                                                                   |
| `CDT::DuplicateVertexError` | `insertVertices` | inserted vertex coincides with an already inserted one                                                                                                                                                |
| `CDT::IntersectingConstraintsError` | `insertEdges`, `conformToEdges` | constraint edges intersect while `CDT::IntersectingConstraintEdges::NotAllowed` is used                                                                                                               |
| `CDT::InvalidEdgeSplitVertex` | `insertEdges`, `conformToEdges` | intersection of constraint edges can not be resolved while `CDT::IntersectingConstraintEdges::TryResolve` is used: split vertex position is breaking triangulation topology due to floating-point rounding errors |
| `CDT::Error` | `insertVertices`, `insertEdges`, `conformToEdges` | triangulation ended up in an unexpected state                                                                                                                                                         |

⚠️ With `CDT_DISABLE_EXCEPTIONS` the library calls `std::terminate` instead of throwing.

<a name="python-bindings"></a>

## Official Python bindings

[PythonCDT](https://github.com/artem-ogre/PythonCDT) can be installed with pip:

```bash
pip install pythoncdt
```

or with conda:

```bash
conda install -c conda-forge pythoncdt
```

<a name="unofficial-bindings"></a>

## Unofficial bindings

- C#: [CSharpCDT](https://github.com/aidannewsome/CSharpCDT)

<a name="contributors"></a>

## Contributors
- [Artem Amirkhanov](https://github.com/artem-ogre)
- [Karl Åkerblom](https://github.com/kalleakerblom)
- [baiwenlei](https://github.com/baiwenlei): dragging and zooming in the viewer
- [Bärbel Holm](https://github.com/eisbaerli): removing duplicates and re-mapping edges
- [Andre Fecteau](https://github.com/AndreFecteau): benchmarking, profiling, and providing a kd-tree implementation a derivative of which was included in CDT
- [msokalski](https://github.com/msokalski): algorithm discussions and suggestions, bug finding
- [alkonior](https://github.com/alkonior): finding, reproducing, and reporting a bug ([#142](https://github.com/artem-ogre/CDT/issues/142))
- [ldcMasa](https://github.com/ldcMasa): finding compilation issue ([#144](https://github.com/artem-ogre/CDT/issues/144))
- [egladil86](https://github.com/egladil86): finding, reproducing, and reporting a bug ([#148](https://github.com/artem-ogre/CDT/issues/148))
- [Som1Lse](https://github.com/Som1Lse): fuzzing CDT: finding, reproducing, and reporting bugs ([#154](https://github.com/artem-ogre/CDT/issues/148))
- [Madrich](https://github.com/Madrich): help with implementing user callbacks ([#178](https://github.com/artem-ogre/CDT/issues/178))
- [davidkellerman](https://github.com/davidkellerman): finding and reproducing bug in KDTree's `nearest` method ([#200](https://github.com/artem-ogre/CDT/issues/200))
- [Boris Clémençon](https://github.com/borisclemencon): finding and reproducing, and reporting a bug ([#204](https://github.com/artem-ogre/CDT/issues/204))
- [Islam Omar](https://github.com/Islam0mar): first implementation of Ruppert refinement
- [Stéphane Mottelet](https://github.com/mottelet): finding, reproducing, and reporting bugs in Ruppert's Delaunay refinement ([#235](https://github.com/artem-ogre/CDT/issues/235), [#237](https://github.com/artem-ogre/CDT/issues/237))

<a name="contributing"></a>

## Contributing
Any feedback and contributions are welcome.

<a name="license"></a>

## License

[Mozilla Public License,  v. 2.0](https://www.mozilla.org/en-US/MPL/2.0/FAQ/)

CDT includes third-party code under other licenses:
- [`predicates.h`](../CDT/include/predicates.h): BSD-3-Clause, see [LICENSE-predicates.txt](../CDT/LICENSE-predicates.txt)

For attribution you can use the following template:
```
This software is based part on CDT (C++ library for constrained Delaunay triangulation):
Copyright © 2019 Leica Geosystems Technology AB
Copyright © The CDT Contributors
Licensed under the MPL-2.0 license.
https://github.com/artem-ogre/CDT
${INSERT_FULL_MPL_2.0_TEXT}
```

<a name="example-gallery"></a>

## Example Gallery
<p align="center"><picture><source media="(prefers-color-scheme: dark)" srcset="./images/A-dark.svg"><img src="./images/A.svg" alt="A" width="377"/></picture> <picture><source media="(prefers-color-scheme: dark)" srcset="./images/A_refined-dark.svg"><img src="./images/A_refined.svg" alt="A" width="377"/></picture> <picture><source media="(prefers-color-scheme: dark)" srcset="./images/A_refined_area-dark.svg"><img src="./images/A_refined_area.svg" alt="A" width="377"/></picture> <picture><source media="(prefers-color-scheme: dark)" srcset="./images/Bean-dark.svg"><img src="./images/Bean.svg" alt="Bean" width="377"/></picture> <picture><source media="(prefers-color-scheme: dark)" srcset="./images/Guitar-dark.svg"><img src="./images/Guitar.svg" alt="Guitar" width="377"/></picture> <picture><source media="(prefers-color-scheme: dark)" srcset="./images/Guitar_no_holes-dark.svg"><img src="./images/Guitar_no_holes.svg" alt="Guitar with holes" width="377"/></picture> <picture><source media="(prefers-color-scheme: dark)" srcset="./images/Guitar_refined-dark.svg"><img src="./images/Guitar_refined.svg" alt="Guitar refined by maximum triangle area" width="377"/></picture> <picture><source media="(prefers-color-scheme: dark)" srcset="./images/LakeSuperior-dark.svg"><img src="./images/LakeSuperior.svg" alt="Lake Superior" width="377"/></picture> <picture><source media="(prefers-color-scheme: dark)" srcset="./images/Sweden-dark.svg"><img src="./images/Sweden.svg" alt="Sweden" width="377"/></picture> <picture><source media="(prefers-color-scheme: dark)" srcset="./images/Sweden_refined-dark.svg"><img src="./images/Sweden_refined.svg" alt="Sweden refined by minimum angle" width="377"/></picture> <a name="overlapping-boundaries-example"/><picture><source media="(prefers-color-scheme: dark)" srcset="./images/Overlapping_boundaries-dark.svg"><img src="./images/Overlapping_boundaries.svg" alt="Overlapping boundaries" width="300"/></picture></a></p>

<a name="bibliography"></a>

## Bibliography
<a name="[1]">[1]</a> Marc Vigo Anglada,
An improved incremental algorithm for constructing restricted Delaunay triangulations,
_Computers & Graphics_,
Volume 21, Issue 2,
1997,
Pages 215-223,
ISSN 0097-8493.

<a name="[2]">[2]</a> Borut   Žalik  and  Ivana   Kolingerová,
An incremental construction algorithm for Delaunay triangulation using the nearest-point paradigm,
_International Journal of Geographical Information Science_,
Volume 17,
Issue 2,
Pages 119-138,
2003,
DOI 10.1080/713811749.

<a name="[3]">[3]</a> Olivier Devillers, Sylvvain Pion, Monique Tellaud,
Walking in a triangulation,
_International Journal of Foundations of Computer Science_,
Volume 13,
Issue 2,
Pages 181-199,
2002

<a name="[4]">[4]</a> Nina Amenta, Sunghee Choi, Günter Rote,
Incremental constructions con BRIO,
_Proceedings of the 19th Annual Symposium on Computational Geometry_,
Pages 211-219,
2003,
DOI 10.1145/777792.777824.

<a name="[5]">[5]</a> Jim Ruppert,
A Delaunay refinement algorithm for quality 2-dimensional mesh generation,
_Journal of Algorithms_,
Volume 18,
Issue 3,
Pages 548-585,
1995,
DOI 10.1006/jagm.1995.1021.
