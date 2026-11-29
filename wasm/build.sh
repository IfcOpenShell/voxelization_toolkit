#!/usr/bin/env bash
set -euo pipefail
mkdir -p /artifacts
emcmake cmake -S /src -B /work/build -G Ninja \
 -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS=-fexceptions \
 -DIFC_SUPPORT=OFF -DOCCT_SUPPORT=OFF -DENABLE_TESTS=OFF -DENABLE_PYTHON_WRAPPER=OFF \
 -DVOXEL_BUILD_WASM_BINDING=ON -DUSE_BUILD_SCRIPT_OUTPUT=OFF \
 -DCMAKE_FIND_ROOT_PATH=/opt/voxel -DCMAKE_PREFIX_PATH=/opt/voxel \
 -DBOOST_ROOT=/opt/voxel -DBOOST_LIBRARYDIR=/opt/voxel/lib \
 -DBoost_USE_STATIC_LIBS=ON -DBoost_NO_BOOST_CMAKE=ON \
 -DEIGEN_INCLUDE_DIR=/sources/eigen-3.4.0 \
 -DRAJA_DIR=/opt/voxel/lib/cmake/raja -DVOXEL_WASM_JSON_INCLUDE_DIR=/opt/voxel/include \
 2>&1 | tee /artifacts/configure.log
grep -E '^(OCCT_SUPPORT|IFC_SUPPORT|ENABLE_PYTHON_WRAPPER|VOXEL_BUILD_WASM_BINDING):BOOL=' /work/build/CMakeCache.txt > /artifacts/features.txt
grep -qx 'IFC_SUPPORT:BOOL=OFF' /artifacts/features.txt
grep -qx 'OCCT_SUPPORT:BOOL=OFF' /artifacts/features.txt
# COPY preserves source timestamps, which may predate cached object files from
# another Docker build. Invalidate toolkit objects by content, not timestamps.
source_hash=$(find /src -type f \( -name '*.cpp' -o -name '*.h' -o -name '*.cmake' -o -name 'CMakeLists.txt' \) -print0 | sort -z | xargs -0 sha256sum | sha256sum | cut -d' ' -f1)
if [[ ! -f /work/build/source.sha256 || "$(cat /work/build/source.sha256)" != "$source_hash" ]]; then
 cmake --build /work/build --target clean
fi
cmake --build /work/build --target voxec_wasm -j"${VOXEL_BUILD_JOBS:-2}" 2>&1 | tee /artifacts/build.log
echo "$source_hash" > /work/build/source.sha256
cp /work/build/wasm/voxec_wasm.mjs /work/build/wasm/voxec_wasm.wasm /artifacts/
mkdir -p /artifacts/licenses
cp /src/LICENSE /artifacts/licenses/voxelization-toolkit.txt
cp /sources/boost_1_86_0/LICENSE_1_0.txt /artifacts/licenses/boost.txt
cp /sources/RAJA/LICENSE /artifacts/licenses/raja.txt
cp /sources/RAJA/tpl/camp/LICENSE /artifacts/licenses/camp.txt
cp /sources/eigen-3.4.0/COPYING.* /artifacts/licenses/
cp /sources/json-LICENSE.MIT /artifacts/licenses/nlohmann-json.txt
cp /src/wasm/sources.lock.json /artifacts/sources.lock.json
test -s /artifacts/voxec_wasm.mjs
test -s /artifacts/voxec_wasm.wasm
if find /artifacts -iname '*ifcopenshell*' -o -iname '*plugin*' | grep .; then exit 1; fi
