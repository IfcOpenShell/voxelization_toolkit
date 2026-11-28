ARG EMSDK_VERSION=5.0.7
FROM emscripten/emsdk:${EMSDK_VERSION} AS sdk
RUN apt-get update && apt-get install -y --no-install-recommends cmake ninja-build git curl bzip2 python3-venv \
 && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv /opt/tools && /opt/tools/bin/pip install cmake==3.31.6
ENV PATH="/opt/tools/bin:${PATH}"
ARG JOBS=6
WORKDIR /sources
RUN curl -fL --retry 3 https://archives.boost.io/release/1.86.0/source/boost_1_86_0.tar.bz2 | tar xj \
 && cd boost_1_86_0 && ./bootstrap.sh --with-libraries=regex,program_options,iostreams,system --prefix=/opt/voxel \
 && printf 'using emscripten : : em++ ;\n' > /sources/user-config.jam \
 && ./b2 -j${JOBS} --user-config=/sources/user-config.jam toolset=emscripten variant=release \
 link=static threading=single cxxflags=-fexceptions -sNO_ZLIB=1 -sNO_BZIP2=1 -sNO_LZMA=1 -sNO_ZSTD=1 install
RUN --mount=type=cache,id=voxel-wasm-occt-781-emsdk507,target=/sources/occt-build,sharing=locked \
 curl -fL --retry 3 https://github.com/Open-Cascade-SAS/OCCT/archive/refs/tags/V7_8_1.tar.gz | tar xz \
 && emcmake cmake -S OCCT-7_8_1 -B occt-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/voxel \
 -DCMAKE_CXX_FLAGS=-fexceptions -DBUILD_LIBRARY_TYPE=Static -DBUILD_MODULE_Draw=OFF \
 -DBUILD_MODULE_Visualization=OFF -DBUILD_MODULE_ApplicationFramework=OFF -DBUILD_MODULE_DataExchange=OFF -DBUILD_MODULE_DETools=OFF \
 -DUSE_TCL=OFF -DUSE_TK=OFF -DUSE_FREETYPE=OFF -DUSE_XLIB=OFF -DUSE_OPENGL=OFF \
 && cmake --build occt-build -j${JOBS} && cmake --install occt-build
RUN git clone --branch v2026.07.0 --depth 1 --recurse-submodules --shallow-submodules https://github.com/LLNL/RAJA.git \
 && test "$(git -C RAJA rev-parse HEAD)" = 80d218eba514a6d51bfd99ab6ebd6fbf83a74ca9 \
 && emcmake cmake -S RAJA -B raja-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/voxel \
 -DCMAKE_CXX_FLAGS=-fexceptions -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DBUILD_SHARED_LIBS=OFF \
 -DENABLE_CUDA=OFF -DENABLE_OPENMP=OFF -DENABLE_TESTS=OFF -DENABLE_GTEST=OFF \
 -DENABLE_EXAMPLES=OFF -DENABLE_BENCHMARKS=OFF -DRAJA_ENABLE_EXERCISES=OFF \
 && cmake --build raja-build -j${JOBS} && cmake --install raja-build
RUN curl -fL --retry 3 https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz | tar xz \
 && mkdir -p /opt/voxel/include/nlohmann \
 && curl -fL --retry 3 https://raw.githubusercontent.com/nlohmann/json/v3.11.3/single_include/nlohmann/json.hpp -o /opt/voxel/include/nlohmann/json.hpp \
 && curl -fL --retry 3 https://raw.githubusercontent.com/nlohmann/json/v3.11.3/LICENSE.MIT -o /sources/json-LICENSE.MIT

FROM sdk AS build
COPY . /src
WORKDIR /src
RUN --mount=type=cache,id=voxel-wasm-toolkit-emsdk507,target=/work/build,sharing=locked bash wasm/build.sh
FROM scratch AS artifacts
COPY --from=build /artifacts/ /
