cmake_minimum_required(VERSION 3.21)
project(voxel LANGUAGES C CXX)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_INSTALL_RPATH "$ORIGIN")
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)
if(MSVC)
    add_compile_options($<$<COMPILE_LANGUAGE:CXX>:/bigobj>)
    add_compile_definitions(BOOST_ALL_NO_LIB)
endif()
set(geometry_default ON)
if(EMSCRIPTEN)
    set(geometry_default OFF)
endif()
option(OCCT_SUPPORT "Enable OCCT shapes and geometry commands" ${geometry_default})
option(IFC_SUPPORT "Enable IfcOpenShell 0.9 support (requires OCCT)" ${geometry_default})
option(ENABLE_TESTS "Build native tests" ON)
option(ENABLE_PYTHON_WRAPPER "Build Python buffer-protocol bindings" OFF)
option(USE_STATIC_MSVC_RUNTIME "Link the static MSVC runtime" OFF)
option(VOXEL_BUILD_WASM_BINDING "Build handwritten WASM bindings" OFF)
if(IFC_SUPPORT AND NOT OCCT_SUPPORT)
    message(FATAL_ERROR "IFC_SUPPORT requires OCCT_SUPPORT")
endif()
if(EMSCRIPTEN AND (IFC_SUPPORT OR OCCT_SUPPORT))
    message(FATAL_ERROR "WASM excludes OCCT and IfcOpenShell; disable both options")
endif()
include(CTest)
set(VOXEL_WITH_OCCT ${OCCT_SUPPORT})
set(VOXEL_WITH_IFC ${IFC_SUPPORT})
configure_file(cmake/voxel_features.h.in voxel_features.h)
include_directories("${CMAKE_CURRENT_BINARY_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}")
set(SWIG_DEFINES)
if(OCCT_SUPPORT)
    list(APPEND SWIG_DEFINES -DWITH_OCCT)
endif()
if(IFC_SUPPORT)
    add_compile_definitions(WITH_IFC)
    list(APPEND SWIG_DEFINES -DWITH_IFC)
endif()

# Standard dependency configuration. The local helper supplies SDK prefixes;
# installed IfcOpenShell targets select the current library names and ABI flags.
if(BOOST_HEADER_ROOT)
    include_directories(BEFORE "${BOOST_HEADER_ROOT}")
endif()
if(OCCT_HEADER_ROOT AND OCCT_SUPPORT)
    include_directories(BEFORE "${OCCT_HEADER_ROOT}")
endif()
find_package(Boost REQUIRED COMPONENTS regex program_options iostreams system)
include_directories(${Boost_INCLUDE_DIRS} ${EIGEN_INCLUDE_DIR})
if(NOT EIGEN_INCLUDE_DIR)
    find_package(Eigen3 CONFIG REQUIRED)
    link_libraries(Eigen3::Eigen)
endif()
if(OCCT_SUPPORT)
    set(OCC_LIBRARY_NAMES TKernel TKMath TKBRep TKGeomBase TKGeomAlgo TKG3d TKG2d
        TKShHealing TKTopAlgo TKMesh TKOffset TKPrim TKBool TKBO TKFillet TKHLR)
    if(OCC_INCLUDE_DIR AND OCC_LIBRARY_DIR)
        include_directories(${OCC_INCLUDE_DIR})
        foreach(name IN LISTS OCC_LIBRARY_NAMES)
            find_library(occt_${name} NAMES ${name} PATHS "${OCC_LIBRARY_DIR}" NO_DEFAULT_PATH REQUIRED)
            list(APPEND OCC_LIBRARIES "${occt_${name}}")
        endforeach()
    else()
        find_package(OpenCASCADE CONFIG REQUIRED)
        include_directories(${OpenCASCADE_INCLUDE_DIR})
        set(OCC_LIBRARIES ${OCC_LIBRARY_NAMES})
    endif()
endif()
if(IFC_SUPPORT)
    if(IFCOPENSHELL_ROOT)
        list(PREPEND CMAKE_PREFIX_PATH "${IFCOPENSHELL_ROOT}/_installed-vs2022-x64")
    endif()
    find_package(IfcOpenShell CONFIG REQUIRED HINTS
        "${IFC_LIBRARY_DIR}/cmake/IfcOpenShell"
        "${IFC_INCLUDE_DIR}/../lib/cmake/IfcOpenShell"
        "${IFC_INCLUDE_DIR}/../lib64/cmake/IfcOpenShell")
    if(NOT IfcOpenShell_VERSION MATCHES "^0\\.9\\.")
        message(FATAL_ERROR "Only IfcOpenShell 0.9 is supported (found ${IfcOpenShell_VERSION})")
    endif()
    set(SCHEMA_VERSIONS ${IFCOPENSHELL_SCHEMA_VERSIONS})
    if(ENABLE_TESTS AND NOT "2x3" IN_LIST SCHEMA_VERSIONS)
        message(FATAL_ERROR "IFC integration fixtures require an IfcOpenShell SDK with IFC2X3 support")
    endif()
    set(IFC_LIBRARIES IfcOpenShell::IfcGeom IfcOpenShell::IfcParse IfcOpenShell::geometry_kernel_opencascade)
    message(STATUS "IfcOpenShell ${IfcOpenShell_VERSION}; schemas: ${SCHEMA_VERSIONS}")
endif()
if(UNIX)
    find_package(Threads REQUIRED)
    if(NOT EMSCRIPTEN AND NOT APPLE)
        set(LIB_RT rt)
        find_library(dl NAMES dl REQUIRED)
    endif()
    add_compile_options(-Wno-deprecated-declarations)
elseif(WIN32)
    add_compile_definitions(_SCL_SECURE_NO_WARNINGS _CRT_SECURE_NO_WARNINGS _UNICODE)
    set(WS2_LIBRARIES ws2_32.lib)
    set(BCRYPT_LIBRARIES bcrypt.lib)
endif()

if (ENABLE_TESTS)

# Download and unpack googletest at configure time
configure_file(CMakeLists.txt.in googletest-download/CMakeLists.txt)
execute_process(COMMAND ${CMAKE_COMMAND} -G "${CMAKE_GENERATOR}" .
  RESULT_VARIABLE result
  WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/googletest-download )
if(result)
  message(FATAL_ERROR "CMake step for googletest failed: ${result}")
endif()
execute_process(COMMAND ${CMAKE_COMMAND} --build .
  RESULT_VARIABLE result
  WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/googletest-download )
if(result)
  message(FATAL_ERROR "Build step for googletest failed: ${result}")
endif()

if(NOT USE_STATIC_MSVC_RUNTIME)
	# Prevent overriding the parent project's compiler/linker
	# settings on Windows
	set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
endif()

# Add googletest directly to our build. This defines
# the gtest and gtest_main targets.
add_subdirectory(${CMAKE_BINARY_DIR}/googletest-src
                 ${CMAKE_BINARY_DIR}/googletest-build
                 EXCLUDE_FROM_ALL)
endif()

if(MSVC)
    SET(BCRYPT_LIBRARIES "bcrypt.lib")
ENDIF()

set(LIBVOXELIZER_HEADER_FILES operation_progress.h progress_writer.h dim3.h sweep.h shift.h collapse.h edge_detect.h fill_gaps.h offset.h polyfill.h resample.h storage.h voxel_chunk.h writer.h factory.h processor.h volume.h voxelizer.h traversal.h memoized_traversal.h lru_cache.h util.h json_logger.h)
list(APPEND LIBVOXELIZER_HEADER_FILES voxel_triangles.h triangle_voxelizer.h voxelizer_options.h hierarchical_traversal.h backend_plugin.h binary_buffer.h indexed_geometry.h)
set(LIBVOXELIZER_SOURCE_FILES offset.cpp operation_progress.cpp tribox3.cpp polyfill.cpp progress_writer.cpp storage.cpp factory.cpp json_logger.cpp backend_loader.cpp triangle_voxelizer.cpp voxel_triangles.cpp hierarchical_traversal.cpp indexed_geometry.cpp)
list(APPEND LIBVOXELIZER_SOURCE_FILES single_pass_voxelizer.cpp storage_arena.cpp)
list(APPEND LIBVOXELIZER_HEADER_FILES storage_arena.h voxel_descriptor.h)
if(NOT OCCT_SUPPORT)
    list(REMOVE_ITEM LIBVOXELIZER_SOURCE_FILES voxel_triangles.cpp)
endif()
set(VOXEL_LIBRARY_KIND SHARED)
if(EMSCRIPTEN)
    set(VOXEL_LIBRARY_KIND STATIC)
    list(REMOVE_ITEM LIBVOXELIZER_SOURCE_FILES backend_loader.cpp)
    list(APPEND LIBVOXELIZER_SOURCE_FILES wasm/backend_loader.cpp)
endif()
add_library(libvoxel ${VOXEL_LIBRARY_KIND} ${LIBVOXELIZER_HEADER_FILES} ${LIBVOXELIZER_SOURCE_FILES})
target_compile_features(libvoxel PUBLIC cxx_std_20)
set_target_properties(libvoxel PROPERTIES OUTPUT_NAME voxel WINDOWS_EXPORT_ALL_SYMBOLS ON)
# CPU and CUDA installations intentionally have separate CMake scopes: importing
# a CUDA-enabled RAJA must never add CUDA requirements to the CPU distribution.
find_package(RAJA 2026.07 CONFIG REQUIRED)
if(RAJA_ENABLE_CUDA OR ENABLE_CUDA)
    message(FATAL_ERROR "The core requires CPU-only RAJA; build plugins/cuda separately with CUDA-enabled RAJA")
endif()
add_library(voxel_cpu_executor STATIC raja_voxelizer.cpp)
target_compile_definitions(voxel_cpu_executor PRIVATE LIBVOXEL_STATIC_DEFINE)
set_target_properties(voxel_cpu_executor PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
target_link_libraries(voxel_cpu_executor PRIVATE RAJA)
if(MSVC)
    target_compile_options(voxel_cpu_executor PRIVATE /Zc:preprocessor /permissive-)
endif()
target_link_libraries(libvoxel PRIVATE voxel_cpu_executor)
if(UNIX AND NOT APPLE AND NOT EMSCRIPTEN)
    # Keep the private RAJA/Camp archive symbols out of the shared C++ API.
    target_link_options(libvoxel PRIVATE "LINKER:--exclude-libs,ALL")
endif()
include(GenerateExportHeader)
generate_export_header(libvoxel EXPORT_FILE_NAME voxel_export.h EXPORT_MACRO_NAME VOXEL_API)
target_include_directories(libvoxel PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>)
list(APPEND LIBVOXELIZER_HEADER_FILES "${CMAKE_CURRENT_BINARY_DIR}/voxel_export.h")
list(APPEND LIBVOXELIZER_HEADER_FILES "${CMAKE_CURRENT_BINARY_DIR}/voxel_features.h")

target_include_directories(libvoxel PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
    $<INSTALL_INTERFACE:include/voxel>)
# SDK dependency discovery can overwrite Boost_LIBRARIES. Retain explicit
# component targets rather than inheriting whichever subset it last requested.
target_link_libraries(libvoxel PUBLIC ${IFC_LIBRARIES} Boost::regex Boost::program_options Boost::iostreams Boost::system ${BCRYPT_LIBRARIES} ${OCC_LIBRARIES} ${LIB_RT} ${dl} ${CMAKE_THREAD_LIBS_INIT} ${WS2_LIBRARIES})

set(LIBVOXEC_HEADER_FILES voxelfile.h voxec.h normal_estimation.h scalar_fields.h segmentation.h)
set(LIBVOXEC_SOURCE_FILES voxec.cpp)
add_library(libvoxec ${VOXEL_LIBRARY_KIND} ${LIBVOXEC_HEADER_FILES} ${LIBVOXEC_SOURCE_FILES})
set_target_properties(libvoxec PROPERTIES OUTPUT_NAME voxel_commands WINDOWS_EXPORT_ALL_SYMBOLS ON)
target_link_libraries(libvoxec libvoxel)
if(VOXEL_BUILD_WASM_BINDING)
    add_subdirectory(wasm)
endif()

if (ENABLE_PYTHON_WRAPPER)
	FIND_PACKAGE(SWIG 4.1)
	IF(NOT SWIG_FOUND)
		MESSAGE(FATAL_ERROR "ENABLE_PYTHON_WRAPPER requires SWIG 4.1 or newer. Disable ENABLE_PYTHON_WRAPPER or fix SWIG paths to proceed.")
	ENDIF()
	INCLUDE(${SWIG_USE_FILE})
	find_package(Python COMPONENTS Interpreter Development.Module)
	IF(NOT Python_FOUND)
		MESSAGE(FATAL_ERROR "ENABLE_PYTHON_WRAPPER enabled, but unable to find Python lib or header. Disable ENABLE_PYTHON_WRAPPER or fix Python paths to proceed.")
	ENDIF()
	set(VOXEL_PYTHON_INSTALL_DIR "lib/python${Python_VERSION_MAJOR}.${Python_VERSION_MINOR}/site-packages/voxec"
	    CACHE STRING "Python package destination, relative to the install prefix or absolute")
	
	INCLUDE_DIRECTORIES(${Python_INCLUDE_DIRS})
	INCLUDE_DIRECTORIES(${CMAKE_CURRENT_SOURCE_DIR})
	link_directories(${Python_LIBRARY_DIRS})
	
	SET(CMAKE_SWIG_FLAGS ${SWIG_DEFINES})
	SET_SOURCE_FILES_PROPERTIES(wrap/wrapper.i PROPERTIES CPLUSPLUS ON)
	swig_add_library(voxec LANGUAGE python SOURCES wrap/wrapper.i)
	# Module linking uses the interpreter's symbols on Unix and the import library
	# on Windows; an extension must not bundle a second Python runtime.
	SWIG_LINK_LIBRARIES(voxec libvoxec Python::Module)

    INSTALL(FILES "${CMAKE_BINARY_DIR}/voxec.py" "${CMAKE_CURRENT_SOURCE_DIR}/module/__init__.py"
            DESTINATION "${VOXEL_PYTHON_INSTALL_DIR}")
    INSTALL(TARGETS ${SWIG_MODULE_voxec_REAL_NAME}
            DESTINATION "${VOXEL_PYTHON_INSTALL_DIR}")
endif()

if (ENABLE_TESTS)
file(GLOB test_filenames tests/*.cpp)
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/test-work")
file(COPY tests/fixtures DESTINATION "${CMAKE_CURRENT_BINARY_DIR}/tests")
set(OCCT_TESTS test_box_surface test_covering test_edges test_fill_gaps
    test_foundation test_hierarchical_traversal test_normal test_offset
    test_parser_assert test_parser_prop_filter test_pca test_space_ids
    test_triangle_voxelizer test_validate test_volume test_voxelizer test_wall)
set(IFC_TESTS test_covering test_foundation test_parser_assert
    test_parser_prop_filter test_space_ids test_wall)
foreach(filename ${test_filenames})
    get_filename_component(test_name ${filename} NAME_WE)
    if(EMSCRIPTEN AND test_name STREQUAL "test_memmap")
        continue()
    endif()
    if(NOT OCCT_SUPPORT AND test_name IN_LIST OCCT_TESTS)
        continue() # These tests exercise the optional OCCT feature.
    endif()
    if(NOT IFC_SUPPORT AND test_name IN_LIST IFC_TESTS)
        continue()
    endif()
    add_executable("${test_name}" ${filename})
    if(test_name STREQUAL "test_backend_loader")
        foreach(fixture incompatible failure)
            add_library(plugin_${fixture} MODULE tests/plugins/${fixture}.cpp)
            target_include_directories(plugin_${fixture} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
            set_target_properties(plugin_${fixture} PROPERTIES OUTPUT_NAME voxel_backend_cuda
                RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/plugin-${fixture}"
                ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/plugin-${fixture}"
                LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/plugin-${fixture}")
            add_dependencies(test_backend_loader plugin_${fixture})
        endforeach()
        target_compile_definitions(test_backend_loader PRIVATE
            VOXEL_BAD_PLUGIN_DIR="$<TARGET_FILE_DIR:plugin_incompatible>"
            VOXEL_FAILURE_PLUGIN_DIR="$<TARGET_FILE_DIR:plugin_failure>")
    endif()
    SET(libvoxec_IF_USED "")
    if ("${test_name}" MATCHES "parser|static_storage|indexed_geometry|space_ids")
    SET(libvoxec_IF_USED libvoxec)
    endif()
    target_link_libraries("${test_name}" gtest_main libvoxel ${libvoxec_IF_USED} ${IFC_LIBRARIES} ${Boost_LIBRARIES} ${OCC_LIBRARIES} ${LIB_RT} ${dl} ${CMAKE_THREAD_LIBS_INIT})
    add_test(NAME "${test_name}" COMMAND "${test_name}")
    set_tests_properties("${test_name}" PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/test-work")
    if(NOT EMSCRIPTEN AND NOT test_name STREQUAL "test_memmap")
        file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/mapped-test-work")
        add_test(NAME "${test_name}_mapped" COMMAND "${test_name}")
        set_tests_properties("${test_name}_mapped" PROPERTIES
            WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/test-work"
            ENVIRONMENT "VOXEL_STORAGE_DIR=${CMAKE_CURRENT_BINARY_DIR}/mapped-test-work")
    endif()
    if(WIN32 AND IFC_SUPPORT AND IFCOPENSHELL_ROOT)
        set_tests_properties("${test_name}" PROPERTIES ENVIRONMENT_MODIFICATION
            "PATH=path_list_prepend:${IFCOPENSHELL_ROOT}/_installed-vs2022-x64/bin;PATH=path_list_prepend:${OpenCASCADE_BINARY_DIR}")
        if(NOT test_name STREQUAL "test_memmap")
            set_tests_properties("${test_name}_mapped" PROPERTIES ENVIRONMENT_MODIFICATION
                "PATH=path_list_prepend:${IFCOPENSHELL_ROOT}/_installed-vs2022-x64/bin;PATH=path_list_prepend:${OpenCASCADE_BINARY_DIR}")
        endif()
    endif()
endforeach()
endif()

add_executable(voxec_exe voxec_main.cpp progress.h)
if(MSVC)
	target_link_options(voxec_exe PRIVATE "/NOIMPLIB")
endif()
target_link_libraries(voxec_exe libvoxec)
set_property(TARGET voxec_exe PROPERTY OUTPUT_NAME voxec)
set_property(TARGET voxec_exe PROPERTY INSTALL_RPATH "$ORIGIN/../lib;$ORIGIN")

install(TARGETS voxec_exe libvoxel libvoxec
    RUNTIME DESTINATION bin
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib)

install(FILES ${LIBVOXELIZER_HEADER_FILES} ${LIBVOXEC_HEADER_FILES} DESTINATION include/voxel)
