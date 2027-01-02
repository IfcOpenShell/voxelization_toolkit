# Voxelization Toolkit
Voxelization Toolkit for (IFC) Building Models

## Introduction

(Building) models are widely different depending on modeller, phase, intended use, software application and version. Conventional BRep and Mesh geometry libraries can have robustness issues coming from floating point rounding errors and tolerances. For these reasons we provide building model analysis functionality using voxels. Comprehensive analysis regardless of modelling choices is enabled by robustly discretizing the complete building model geometry. The integer math is robust and easy to understand.

## Use cases

The toolkit presented here has been used for:

* Reliably compute volume (e.g entire building volume above and under ground; quantity calculation for non-manifold element geometries)
* Evacuation analysis (providing a length to nearest exit for every reachable place in the model; taking into account obstacles)
* Building code compliance (e.g of space dimensions taking into account contained elements)
* Safety analysis (by analysing reachable space and fall hazards)
* Detection of exterior elements (by calculating interior volume using neighbour traversal)
* Model conversion (e.g for acoustic analysis - eroding small elements - using PCA to export slanted surfaces derived from voxel grid)
* ...

## Examples

Three examples (including visualization) are elaborated in python code in `./python/voxec`

#### Headroom height

Calculate headroom height in the model taking all geometric elements into account

![](img/heights.png)

#### Evacuation distance

Calculate distance to the exterior for any point in the model taking into account obstacles

![](img/evacuation_distance.png)

#### Exterior elements

Geometricaly assess exterior elements on multi-aspect models as BIM authoring tools often have erroneous IsExternal properties specified.

![](img/exterior_interior.png)

## Installation

The `voxec(.exe)` runtime interpreter can be installed using the Anaconda (conda) package manager from the ifcopenshell channel.

```
conda install -c conda-forge ifcopenshell=v0.7.0
conda install -c ifcopenshell voxelization_toolkit
```

## Building and execution

Provide dependency prefixes and a CPU-only RAJA 2026.07 installation. The host
and its private RAJA executor use C++20. On Windows use the dynamic MSVC CRT.

```sh
cmake -S . -B build/native -DCMAKE_PREFIX_PATH=/path/to/sdk -DRAJA_DIR=/path/to/raja-cpu/lib/cmake/raja
cmake --build build/native --config Release
ctest --test-dir build/native -C Release --output-on-failure
cmake --install build/native --config Release --prefix build/install
```

Native geometry defaults on: `OCCT_SUPPORT` requires OCCT and `IFC_SUPPORT`
requires OCCT plus an IfcOpenShell 0.9 SDK. Disable both for a geometry-free build.
The default is `single_pass` CPU; select RAJA CPU with `--execution-mode two_pass`,
or CUDA with `--execution-mode two_pass --backend cuda --device 0`. Single-pass CUDA is an error.

Build `plugins/cuda` separately against CUDA-enabled RAJA and install the plugin
beside the core library; `VOXEL_BACKEND_PATH` overrides that directory. CPU needs no CUDA.
Enable `ENABLE_PYTHON_WRAPPER` for Python bindings. See [WASM builds and bindings](wasm/README.md).

## Quick tutorial

0. Perform the installation steps above
1. Create a new empty folder with:
    - `voxelfile.txt`; contents of https://github.com/opensourceBIM/voxelization_toolkit/blob/e9ce7e0c5569da67c9953bcd4e6496b5ce1c3699/tests/fixtures/voxelfile1.txt
    - `duplex.ifc`; contents of https://github.com/opensourceBIM/voxelization_toolkit/blob/e9ce7e0c5569da67c9953bcd4e6496b5ce1c3699/tests/fixtures/duplex.ifc
2. `cd` to the directory in powershell/bash and run:
    `voxec voxelfile.txt`
3. Observe an output is printed like below as the flow of the procedure defined in `voxelfile.txt` is executed.
```
[                                                  ]
  severity: notice
  message: executing {statement}
  time: 2024:10:25 14:36:43.283
  statement:
    text: file = parse("duplex.ifc")
[#####                                             ]
  severity: notice
  message: executing {statement}
  time: 2024:10:25 14:36:43.392
  statement:
    text: surfaces = create_geometry(file)
[###########                                       ]
  severity: notice
  message: executing {statement}
  time: 2024:10:25 14:36:44.575
  statement:
    text: slabs = create_geometry(file,include={"IfcSlab"})
```
4. Now add a line in `voxelfile.txt`:
  `export_point_cloud(outmost_voxels, "outmost_voxels.obj")` (ensure the file ends with a newline)
5. and rerun voxec.
6. The exported file can now be visualized for example in Blender.

![](img/duplex_outer_voxel_pointcloud.png)

## Usage

Recommended usage is using the `voxec` runtime interpreter, which takes an input "voxelfile" which describes a series of commands. The grammar of such as voxelfile is:

```
iden = alpha (alnum | '_')*
statement = iden '=' function_call
quoted_string = '"' (char - '"')* '"'
sequence = '{' quoted_string? (',' quoted_string)* '}'
value = strict_double | int_ | quoted_string | iden | sequence
function_arg = iden '=' value
function_args = function_arg? (',' function_arg)*
function_call = iden '(' function_args ')'
argument_list = iden? (',' iden)*
function_def = "function" iden '(' argument_list ')' statement* "return" iden
start = (statement | function_def)*
```

For example:

```
file = parse("duplex.ifc")
slabss = create_geometry(file, include={"IfcSlab"})
roofss = create_geometry(file, include={"IfcRoof"})
slabs = voxelize(slabss)
roofs = voxelize(roofss)
floors_surface = subtract(slabs, roofs)
floor_volume = volume2(floors_surface)
floors = union(floors_surface, floor_volume)
floors_surface = collapse(floors, 0, 0, -1)
num = count(floors_surface)
```

A list of available commands is provide below.

## Temporary storage

Heap allocation is the default. Native `--storage-dir PATH`, `VOXEL_STORAGE_DIR`,
or Python/C++ `set_storage_dir(path)` select an existing writable directory for
new voxel/scratch allocations; an empty path selects heap. Existing allocations
keep their original arena. Files are reclaimed after the last owner or process exit;
they cannot be reopened as persistent grids. WASM uses heap allocation.

## Available commands:

### assert()

Asserts that a certain the voxel grid or integer value specified in `input` represents a count greater than zero.

name|required|type
---|---|---
input|Y|voxels,integer

### collapse()

Reduce the volume of components along the direction vector <dx dy dz> to 1. Useful to calculate floor area by eliminating the thickness of floor slabs. This is the reverse of extrusion.

name|required|type
---|---|---
input|Y|voxels
dx|Y|length
dy|Y|length
dz|Y|length
until|n|voxels
max|n|integer


### collapse_count()

Same as collapse() but return voxel grid of type uint32 with the number of collapsed voxels.

name|required|type
---|---|---
input|Y|voxels
dx|Y|length
dy|Y|length
dz|Y|length
until|n|voxels
max|n|integer


### component_foreach()

Apply a function to each connected component individually

name|required|type
---|---|---
input|Y|voxels
function|Y|string
argument|Y|string


### constant_like()

Return a constant voxel grid of type `type` with value `value` with the same dimensions as `input`.

name|required|type
---|---|---
input|Y|voxels
value|Y|integer
type|n|string


### copy()

Return a copy of `input`, optionally with a different type.

name|required|type
---|---|---
input|Y|voxels
type|n|string


### count()

Count the number of non-zero voxels in `input`. This is information is present as meta-data on most voxel region types.

name|required|type
---|---|---
input|Y|voxels


### count_components()

Count the number of connected components in `input`.

name|required|type
---|---|---
input|Y|voxels

Component commands (`count_components`, `print_components`, `describe_components`,
`keep_components`, `component_foreach`, and `label_components`) accept one optional
search range:

name|required|type|meaning
---|---|---|---
cube_size|n|integer|Positive odd cube side length; 3 includes all 26 immediate neighbours
manhattan_distance|n|integer|Non-negative maximum sum of absolute coordinate differences
euclidean_distance|n|real|Finite non-negative maximum straight-line distance

Distances are inclusive and measured between voxel centers in voxel units,
independently of voxel size. The range options are mutually exclusive. With no
range, connectivity uses the six face neighbours. Connections are transitive;
gaps may be bridged without adding voxels. A range of zero (or `cube_size=1`)
leaves each occupied voxel separate. Large windows scan more grid cells.
For `component_foreach`, an explicit range selects spatial components even for
uint32 input; without a range, its existing uint32 value grouping is preserved.

### label_components()

Return a uint32 grid with a distinct positive integer label for each connected
component of occupied voxels, regardless of their input values. Empty cells
remain zero. Labels start at 1 in traversal order; the input and grid geometry
are preserved. Accepts `input` and the optional search ranges above.

```text
labels = label_components(input, cube_size=5)
n = count_components(input, manhattan_distance=2)
labels = label_components(input, euclidean_distance=2.5)
```

### count_neighbours()

Returns a new u32 grid with for every voxel the number of neighbours counted, with 6 or 26 for `connectivity`.

name|required|type
---|---|---
input|Y|voxels
connectivity|Y|integer

### create_geometry()

Create geometry from a set of IFC building model inputs (uses IfcOpenShell, result is a set of OpenCASCADE solids)

name|required|type
---|---|---
input|Y|ifcfile
include|n|sequence
exclude|n|sequence
optional|n|integer
only_transparent|n|integer
only_opaque|n|integer
include_name|n|string
exclude_name|n|string

`include_name` and `exclude_name` are case-sensitive ECMAScript regular
expressions searched within the decoded IFC element Name (not its STEP-escaped
representation). Use `^` and `$` to require a full-name match. They work alongside
the existing entity-type and transparency filters: an element must satisfy all
active filters. When both name patterns match, exclusion wins. Matching uses the
element's own name, including for building-element parts, rather than its parent's
name. Missing names are treated as empty strings. Invalid patterns report an
argument-specific error. Name filtering occurs after iterator geometry creation,
before compound extraction and this operation's triangulation.

```text
surfaces = create_geometry(file, exclude={"IfcRailing"}, exclude_name="\w+Einfügepunkt\w+")
```

Native voxec strings preserve regex backslashes literally; Python callers must
use a raw string or escape their backslashes. UTF-8 names/patterns are converted
to wide characters for matching; character classes such as `\w` use the process
environment's locale. The example matches a decoded name such as
`NY_Einfügepunkt_Körper:EG:13995293`, including when the IFC stores umlauts using
STEP `\X\FC` and `\X\F6` escapes.


### describe_components()

Print information on the connected components in `input`. Writes JSON information to a new file in `ouput_path`.

name|required|type
---|---|---
output_path|Y|string
input|Y|voxels


### describe_group_by()

Takes the component labels in `groups` and print information on the components selected by these individual labels in `input`. Writes JSON information to a new file in `ouput_path`.

name|required|type
---|---|---
output_path|Y|string
input|Y|voxels
groups|Y|voxels
use_bits|n|integer
conserve_memory|n|integer
only_counts|n|integer

### dump_surfaces()

Revoxelize `input_surfaces` and dump information to `output_path` when intersecting with `input_voxels`

name|required|type
---|---|---
input_voxels|Y|voxels
input_surfaces|Y|surfaceset
output_path|Y|string

### dimensionality_estimate()

Use PCA to estimate the local dimensionality for individual voxels. The three eigen values that are returned in a new grid describe the degree of variance along the principal axes. When these eigenvalues are roughly equal the voxel van be considered part of a 3d component. If there is one eigenvalue considerably greater than the other two, it constitutes a part of 1d component. Etc.

For each individual voxel a neighbourhood consisting of voxels within a topological distance of `max_depth` voxels is formed. For voxels on the edge of a component this means an assymetric neighborhood is formed, because the neighborhood extends inwards into the component, but outwards there are no neighbours. This affects the distribution of eigenvalues. In order to get a more uniform distribution of eigenvalues within a component, the `reposition=1` can be used, which first takes a neighborhood of `max_depth` voxels and then takes the mean of that to be the seed of a second neighborhood traversal of `max_depth_2` voxels. This effectively moves the center of the neighborhood inwards.

name|required|type
---|---|---
input|Y|voxels
max_depth|n|integer
max_depth_2|n|integer
distance_2|n|real
neighbourhood_size|n|integer
reposition|n|integer

### export_csv()

Exports a voxel grid to CSV.

name|required|type
---|---|---
input|Y|voxels
filename|Y|string


### export_ifc()

Exports a subset of the IFC model in `input` depending on the whether a revoxelization of `input_surfaces` (previously computed from `input`) intersects with `input_voxels`.

name|required|type
---|---|---
input|Y|ifcfile
input_voxels|Y|voxels
input_surfaces|Y|surfaceset
output_path|Y|string


### export_json()

Same as `export_ifc()`, but don't serialize a full IFC model but rather element identifiers.

name|required|type
---|---|---
input|Y|ifcfile
input_voxels|Y|voxels
input_surfaces|Y|surfaceset
output_path|Y|string


### export_point_cloud()

Similar to export_csv() but a different format.

name|required|type
---|---|---
input|Y|voxels
filename|Y|string


### estimate_surface_area()

Estimates the area represented by a thin-walled normal/curvature voxel grid.
Returns a scalar in squared model units. Each occupied voxel contributes
`h² * sqrt(nx² + ny² + nz²) / (abs(nx) + abs(ny) + abs(nz))`, using the input grid's
voxel size `h` to compensate for staircasing. A tilted surface intersects more
voxels than an axis-aligned surface of equal area. Therefore the contribution
per voxel amounts to 0.577h² and h² for an axis-aligned estimated normal.

Relative to the precise input surface there is still an error from
stratification to a finite resolution and blended normals near edges from the
PCA neighbourhoods.

name|required|type
---|---|---
input|Y|voxels (normal/curvature)

### exterior()

Computes the exterior of `input` by starting traversal from a point outside of the bounding box of `input`.

`test_bounds` defaults to `1`/`true`, retaining the padding and outside-fill
checks. Set it to `0`/`false` to fill connected empty voxels regardless of those
checks, including on an empty input. Without an explicit seed, this mode starts
at local voxel `(0,0,0)`.

`seed` optionally selects a corner of the full grid domain: one of `minx`/`maxx`,
`miny`/`maxy`, and `minz`/`maxz`, joined by underscores, such as
`minx_miny_minz` or `minx_miny_maxz`. Maxima select the last voxel on each axis.
The chosen corner must be empty. With bounds testing enabled and no seed,
the existing automatic seed selection is retained. The input barrier is excluded
from the result; union it with the fills when checking full-domain coverage.

name|required|type
---|---|---
input|Y|voxels
test_bounds|N|integer (boolean accepted by Python/JS)
seed|N|string

### fill_gaps()

Fills 1-sized holes in `input`.

name|required|type
---|---|---
input|Y|voxels


### fill_volume()

Fills the interior volume of the bounded region in `input`.

name|required|type
---|---|---
input|Y|voxels


### filter_attributes()

Filters the ifc elements in `input` based on attribute values. Use keyword arguments to specify attribute names and values.

name|required|type
---|---|---
input|Y|ifcfile


### filter_properties()

Filters the ifc elements in `input` based on property values. Use keyword arguments to specify property names and values.

name|required|type
---|---|---
input|Y|ifcfile

### free()

Frees storage associated with a voxel grid. Use with caution.

name|required|type
---|---|---
input|Y|voxels

### greater_than()

Returns a binary voxel grid where the uint32 values in `input` are greater than `rhs`.

name|required|type
---|---|---
input|Y|voxels
rhs|Y|integer


### halfspace()

Create a half space (size provided by `input`) based on the plane equation `a b c d`.

name|required|type
---|---|---
input|Y|voxels
a|Y|real
b|Y|real
c|Y|real
d|Y|real


### hierarchical_traversal()

Refines a coarse surface barrier around its exterior boundary, using the original
geometry and seeds in empty cells inside the grid. `factor` is at least 2 (default 2);
`levels` defaults to 1, with zero returning coarse traversal.

```text
fine = hierarchical_traversal(coarse, surfaces=surfaces, seed=seed, factor=2, levels=2)
```

The result is the finest exterior mask: one means reachable exterior, while zero
within allocated chunks means unreached or surface. For refined results, null chunks
are unclassified; complement only the allocated domain. Refinement cannot recover openings missed
by the coarse grid.

For indexed buffers use `hierarchical_traversal_indexed(coarse, vertices, indices, seed, ...)`.
Optional [triangle ranges](#voxelize_indexed) conservatively filter geometry during refinement.

### intersect()

Returns the intersection of `a` and `b`.

name|required|type
---|---|---
a|Y|voxels
b|Y|voxels
if_non_empty|n|integer


### invert()

Returns the inversion of `input`. Should only be used on binary voxel grids.

name|required|type
---|---|---
input|Y|voxels


### json_stats()

Writes json statistics of currently defined variables (potentially filtered by `variables`).

name|required|type
---|---|---
output_path|Y|string
variables|n|sequence

### keep_components()

Keep only the connected components in `input` with size greater or equal to `min_size`.

name|required|type
---|---|---
input|Y|voxels
min_size|Y|integer


### keep_neighbours()

Keeps only voxels with the `num_neighbours` amount of neighbours. Connectivity should be 6 or 26.

name|required|type
---|---|---
input|Y|voxels
num_neighbours|Y|integer
connectivity|Y|integer


### less_than()

Returns a binary voxel grid where the uint32 values in `input` are less than `rhs`.

name|required|type
---|---|---
input|Y|voxels
rhs|Y|integer


### local_move()

Move the created IFC geometry along their local coordinate axis, can be used to create thicker volumes for doors or windows for example.

name|required|type
---|---|---
input|Y|surfaceset
dx|Y|real
dy|Y|real
dz|Y|real
VOXELSIZE|n|real


### local_sweep()

Sweeps the created IFC geometry along their local coordinate axis, can be used to create thicker volumes for doors or windows for example.

name|required|type
---|---|---
input|Y|surfaceset
dx|Y|real
dy|Y|real
dz|Y|real
VOXELSIZE|n|real


### mesh()

Create a OBJ triangle mesh from the voxel interior. When `use_value` is specified create interfaces between segments with different values. When `with_components` is specified numeric identifiers are assigned to the connected components.

name|required|type
---|---|---
input|Y|voxels
filename|Y|string
use_value|n|integer
with_components|n|integer
groups|n|voxels
with_vertex_normals|n|integer

### normal_estimate()

Estimate packed normals and curvature using local PCA. `max_depth` is a
nonnegative radius in voxel units. `neighbourhood="topological"` (default)
uses connected 26-neighbour paths with costs 1, sqrt(2), sqrt(3).
`neighbourhood="window"` uses the inclusive axis-aligned cube of side
`2 * max_depth + 1`, including occupied samples across gaps. Both modes clip
to the input grid and support `THREADS`.

name|required|type
---|---|---
input|Y|voxels
max_depth|Y|integer
neighbourhood|n|string


### eigen_value(), extract_scalar(), elemwise arithmetic

`eigen_value(input, max_depth, neighbourhood="topological")` shares the PCA
kernel and neighbourhood options of `normal_estimate`. It returns `eigenvalues`
records containing three float32 population covariance eigenvalues in ascending
order: `eigenvalue_0 <= eigenvalue_1 <= eigenvalue_2`. Values are in squared
world units, using voxel-center samples. Isolated points have three zeros.

`extract_scalar(input, field)` returns a `float32` grid with the same occupied
support. Fields are `curvature`, `nx`/`normal_x`, `ny`/`normal_y`, `nz`/`normal_z`
for normal records; `eigenvalue_0`, `eigenvalue_1`, `eigenvalue_2` for eigenvalue
records; and `value` for scalar grids. Packed normal fields are decoded.
`filter` accepts these same fields and preserves the original record type.

`elemwise_add(a, b)`, `elemwise_subtract(a, b)`, `elemwise_multiply(a, b)`
(alias `elemwise_multiple`) and `elemwise_divide(a, b)` accept scalar grids
and return float32 values on their common occupied support. Origins, voxel sizes,
and extents must match. Division by zero and nonfinite/overflow results are
omitted. Valid zero results remain occupied. `intersect(records, scalar_mask)`
and `subtract(records, scalar_mask)` can apply the resulting selection to the
original record grid while retaining its values.

For ascending eigenvalues, planarity is `(lambda1 - lambda0) / lambda2`,
linearity is `(lambda2 - lambda1) / lambda2`, scattering is `lambda0 / lambda2`,
and curvature is `lambda0 / (lambda0 + lambda1 + lambda2)`. A zero denominator
marks an undefined ratio rather than a surface. The STO example in
[examples/mayavi/sto_pipeline.voxec](examples/mayavi/sto_pipeline.voxec) exposes
each scalar stage for experimentation.

The `float32` descriptor occupies 32 bits and differs from `uint32` by type
identity. The `eigenvalues` descriptor occupies 96 bits. Their native storage
uses all-positive-zero bytes for empty cells and negative zero in component 0
for occupied all-zero records. Bulk buffers preserve that sign bit; test
`value != 0 || signbit(value)` for float occupancy (any component for triples).
In C++, use `float_record<N>::occupied({...})` when writing values, or
`voxel_scalars::write` for a float32 grid. Grid `Get(position)` reports occupancy.
Python and WASM domain buffers decode to float32 arrays (one or three channels).

### offset()

Returns a new voxel grid where neighbours of voxels in `input` are set.

name|required|type
---|---|---
input|Y|voxels


### offset_xy()

Returns a new voxel grid where XY-neighbours of voxels in `input` are set.

name|required|type
---|---|---
input|Y|voxels
d|Y|length


### outmost()

Returns the outmost (rightmost actually) connected component in `input`.

name|required|type
---|---|---
input|Y|voxels


### parse()

Parse the IFC building model using IfcOpenShell

name|required|type
---|---|---
input|Y|string


### plane()

Create a 1-thickness plane from the plane equation in `a b c d`.

Without OCCT, `plane` returns a bit mask of voxel cells intersecting
`a*x + b*y + c*z + d = 0` within the input grid domain. Cells touching the
plane are included, so a plane exactly on a cell boundary includes both sides.
The matching `halfspace` mask selects voxel centers where the expression is
nonpositive. These masks can be used directly in voxel boolean commands;
OCCT builds return geometry for voxelization.

name|required|type
---|---|---
input|Y|voxels
a|Y|real
b|Y|real
c|Y|real
d|Y|real


### print_components()

Print information on the connnected components in `input`.

name|required|type
---|---|---
input|Y|voxels


### print_values()

Print information on the values in `input`.

name|required|type
---|---|---
input|Y|voxels


### repeat_slice()

name|required|type
---|---|---
input|Y|voxels
axis|Y|integer
location|Y|real
repetitions|Y|integer


### resample()

Resample the voxel grid in `input` using an integer factor. Use negative values for downsampling.

name|required|type
---|---|---
input|Y|voxels
factor|Y|integer


### segment()

Apply segmentation using a voxel grid obtained from `normal_estimate()`.

name|required|type
---|---|---
input|Y|voxels
angular_tolerance|n|real
max_curvature|n|real


### set()

Set an individual voxel on grid in `input`.

name|required|type
---|---|---
x|Y|length
y|Y|length
z|Y|length
input|n|voxels

### shift()

Shift the voxels in `input` along the direction vector `dx dy dz`.
All occupied voxel values are copied unchanged, including uint8 values and
complete normal/curvature records.

name|required|type
---|---|---
input|Y|voxels
dx|Y|length
dy|Y|length
dz|Y|length
until|n|voxels
max|n|integer


### subtract()

Subtract `b` from `a`.

name|required|type
---|---|---
a|Y|voxels
b|Y|voxels
if_non_empty|n|integer


### sweep()

Sweeps the voxels in `input` along the direction vector `dx dy dz`.
Each swept voxel receives the source's complete value. The existing uint32
count behavior is retained: its value scales the sweep distance. Other types
use the direction's distance directly. Overlapping sweeps keep the value from
the last visited source voxel.

name|required|type
---|---|---
input|Y|voxels
dx|Y|length
dy|Y|length
dz|Y|length
until|n|voxels
max|n|integer


### traverse()

Perform traversal on the voxels in `input` starting from the selection in `seed`, optionally with along a maximum number of voxels in `depth`. Operates on 6 or 26 connectivity. Returns a binary voxel grid by default but can also return uint32, in which case, when using 26-connectedness, values are multiples of [10, 10 * sqrt(2), 10 * sqrt(3)].

name|required|type
---|---|---
input|Y|voxels
seed|Y|voxels
depth|n|length
connectedness|n|integer
type|n|string


### union()

Returns the union of `a` and `b`.

name|required|type
---|---|---
a|Y|voxels
b|Y|voxels
if_non_empty|n|integer


### volume()

`DEPRECATED use volume2()` Returns the bounded interior region of `input`.

name|required|type
---|---|---
input|Y|voxels


### volume2()

Returns the bounded interior region of `input`. Calculated as the inversal of the exterior.

name|required|type
---|---|---
input|Y|voxels


### voxelize()

Voxelizes the geometry obtained from an IFC input file. Use `method='volume'` to have individual element interiors filled (computationally more complex).

For adaptive exterior classification and refinement, see
[`hierarchical_traversal`](#hierarchical_traversal).

name|required|type
---|---|---
input|Y|surfaceset
VOXELSIZE|n|real
type|n|string
method|n|string


### voxelize_indexed()

`voxelize_indexed(vertices, indices, ...)` accepts packed XYZ Float32/Float64
vertices and triangle indices in UInt8/UInt16/UInt32 or nonnegative Int32 format.
Inputs are copied; malformed buffers and invalid indices are rejected. Raw bytes
are little-endian Float32 vertices/UInt32 indices by default; override with
`vertex_type`/`index_type` (including `index_type="uint8"` for byte indices).

Options include `VOXELSIZE`, `CHUNKSIZE`, `method` (`surface`/`volume`), and `type`
(`bit`, `uint8`, `uint32`, `float32`, `eigenvalues`, `normal_curvature`). Indexed input defaults to `two_pass` CPU,
also accepts `execution_mode="single_pass"`, and requires no geometry SDK.
Optional `grid` fixes origin, bounds and chunk layout (sizes must match); geometry
outside it is clipped. Otherwise nonnegative `padding` expands bounds in voxels.

Triangle rasterization and grid-native plane masks use half-open cells
`[i,i+1)` on each axis: an exact boundary belongs to its positive-side cell.
No numerical epsilon is added to overlap tests. Conservative range culling may
retain extra candidates, but only the overlap predicate marks occupied voxels.
Explicit `epsilon` still expands cells when
requested by the caller. Both indexed execution modes preserve fractional vertex
coordinates separately from integral grid-local offsets; changing an allocated
origin therefore does not change boundary ownership. Model-space offsets remain
available; absolute vertex coordinates are not converted to `int64`.

The triangle backend buffer now has 12 doubles per triangle (nine relative vertex
components followed by three integral local offsets). Backend plugin ABI is **2**;
existing CUDA plugins must be rebuilt, and incompatible binaries are rejected.

Optional `ranges` contains little-endian UInt32 `(first_triangle, triangle_count)` pairs
covering all triangles in order, without gaps, overlap or empty groups.
Surface mode combines all triangles; volume mode fills each range independently
and unions the results. Without ranges, volume mode fills the combined mesh.

Python accepts contiguous buffer objects, including NumPy arrays; NumPy is optional.

### zeros()

Return a new empty voxel grid filled with zeros, same size as `input`.

name|required|type
---|---|---
input|Y|voxels

## Explicit numeric and length arguments

Command specifications can declare `length`, a shorthand for `integer|real`.
Each such argument also accepts an `i` suffix to force integer interpretation
and an `f` suffix to force real interpretation: `dx`, `dxi`, `dxf`. The suffixes
have no underscore. Generated aliases are optional keyword alternatives;
supplying any one satisfies a required argument, and supplying multiple forms
is an error. Original positional argument order is preserved.

For geometric lengths, integers are voxel counts and reals are physical lengths
in the model's units. With `VOXELSIZE=0.25`, `dxi=1` shifts one voxel whereas
`dxf=1` shifts four voxels. This removes JS's ambiguity between `1` and `1.0`.
Aliases are also generated for numeric filters and normal-direction arguments;
those commands retain their existing numeric semantics without unit conversion.

```js
toolkit.run('shift', [grid], {dxi: 1, dyi: 0, dzi: 0});
toolkit.run('shift', [grid], {dxf: 1, dyf: 0, dzf: 0});
```

## Voxel value types

`MAX_VOXEL_VALUE_SIZE` defaults to 16 bytes, sufficient for every supported
record. It can be increased at build time. `voxel_value_buffer` is shorthand for
`std::array<uint8_t, MAX_VOXEL_VALUE_SIZE>`; grid and chunk `Get(position, buffer)`
and `Set(position, buffer)` overloads copy values without type-specific casts.
Reads zero unused bytes and missing voxels. Records larger than the buffer are
rejected. Primitive chunks support readback; setting through the grid materializes
them before writing, as with the existing setters.

Voxel type identity is available separately from its storage size:
`storage.value_type()` returns a descriptor with `name()` and
`get_size_in_bits()`. In C++, use
`storage.has_value_type(normal_and_curvature_t{})` for a semantic type check.
Descriptors retain their C++ type identity when copied into `voxel_desc_t`;
equal bit widths do not imply equal types. `value_bits()` remains available for
buffer sizing. Python exposes `value_type()` and `has_value_type(descriptor)`;
WASM exposes `valueType()` and `hasValueType({name, bits})`, with the same
descriptor in `info().valueType`.

## Occupied voxel bounds

Python `grid.occupied_bounds()` returns inclusive `(minimum_xyz, maximum_xyz)` global
voxel indices, or `None` when empty. WASM exposes the same bounds as
`grid.occupiedBounds()` and `grid.info().occupiedBounds`, returning `null` when empty.

## Projection and filtering

```python
plane = voxec.run('project', grid, axis='Z', direction=-1)
labels = voxec.run('filter', grid, equal=42)
flat = voxec.run('filter', normals, field='curvature', less=0.03)
```

`project(input, axis, direction)` projects all occupied voxels onto a single
voxel plane at the minimum occupied index (`-1`) or maximum occupied index
(`+1`) along `X`, `Y` or `Z` (case insensitive). It returns a bit mask on the
same grid, merging overlapping projected voxels.

`filter(input, equal=None, less=None, more=None, field='value')` retains occupied
voxels and their original values. Supply at least one comparison; multiple
comparisons must all match. `less` and `more` are strict. Scalar grids use
`field='value'`; normal/curvature grids accept `nx`, `ny`, `nz` or `curvature`, and eigenvalue grids
accept `eigenvalue_0`, `eigenvalue_1`, or `eigenvalue_2`.
Normal fields use decoded values (packed integers divided by 32766).

The commands are also available through `toolkit.run('project', [grid],
{axis: 'Z', direction: -1})` and `toolkit.run('filter', [grid], {equal: 42})`.

`filter_normal(input, nx, ny, nz, tol)` retains normal/curvature records where
`abs(dot(unit(nx, ny, nz), decoded_normal)) < tol`. Opposite normal directions
are equivalent. The finite nonzero query direction is normalized; stored normals
are decoded by dividing the packed components by 32766. Zero normals are excluded.
`tol` is a finite dot-product threshold in `[0, 1]`, with a strict boundary.
All four packed components of matching records are preserved.

```python
vertical = voxec.run('filter_normal', normals, nx=0., ny=0., nz=1., tol=0.15)
```

This example keeps normals almost perpendicular to Z (near-vertical surfaces).
WASM: `toolkit.run('filter_normal', [normals], {nx: 0, ny: 0, nz: 1, tol: 0.15})`.
