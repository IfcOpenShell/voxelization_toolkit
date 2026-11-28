cmake_minimum_required (VERSION 3.21)
project (voxel)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_INSTALL_RPATH "$ORIGIN")
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(MSVC)
    add_compile_options($<$<COMPILE_LANGUAGE:CXX>:/bigobj>)
endif()

OPTION(IFC_SUPPORT "Build Volization Toolkit with IFC support (requires IfcOpenShell/master)." ON)
OPTION(USE_STATIC_MSVC_RUNTIME "Link to the static runtime on MSVC." OFF)
OPTION(ENABLE_TESTS "Enable tests." ON)
OPTION(USE_BUILD_SCRIPT_OUTPUT "Use the ifcopenshell nix/build-all.py or win/build-all.cmd build script output to find dependencies." ON)
OPTION(ENABLE_PYTHON_WRAPPER "Enable Python wrapper." OFF)
option(VOXEL_BUILD_WASM_BINDING "Build handwritten WASM command bindings" OFF)
if(EMSCRIPTEN AND IFC_SUPPORT)
    message(FATAL_ERROR "WASM excludes IfcOpenShell support; configure IFC_SUPPORT=OFF")
endif()

# Current IfcOpenShell Windows build/install layout.
if(WIN32 AND EXISTS "${IFCOPENSHELL_ROOT}/_installed-vs2022-x64/lib")
    set(USE_BUILD_SCRIPT_OUTPUT OFF)
    set(IFC_INCLUDE_DIR "${IFCOPENSHELL_ROOT}/_installed-vs2022-x64/include")
    set(IFC_LIBRARY_DIR "${IFCOPENSHELL_ROOT}/_installed-vs2022-x64/lib")
    set(IFC_DEPS "${IFCOPENSHELL_ROOT}/_deps-vs2022-x64-installed" CACHE PATH "IfcOpenShell dependency installation root")
    set(OCC_INCLUDE_DIR "${IFC_DEPS}/opencascade-7.8.1/inc")
    set(OCC_LIBRARY_DIR "${IFC_DEPS}/opencascade-7.8.1/win64/lib")
    set(BOOST_ROOT "${IFCOPENSHELL_ROOT}/_deps/boost_1_86_0")
    set(BOOST_LIBRARYDIR "${BOOST_ROOT}/stage/vs2022-x64/lib")
    set(Boost_DIR "${BOOST_LIBRARYDIR}/cmake/Boost-1.86.0")
    set(Boost_USE_STATIC_LIBS ON)
    set(Boost_NO_BOOST_CMAKE ON)
    set(GMP_LIBRARY_DIR "${IFC_DEPS}/mpir")
    set(MPFR_LIBRARY_DIR "${IFC_DEPS}/mpfr")
    set(EIGEN_INCLUDE_DIR "${IFC_DEPS}/Eigen")
    include_directories("${IFC_DEPS}/json")
    # Installed folders can retain libraries from older schema configurations.
    # Prefer the current build and read its configured schemas instead of globbing
    # stale installed mapping libraries.
    set(IFC_BUILD_DIR "${IFCOPENSHELL_ROOT}/_build-vs2022-x64")
    if(IFC_SUPPORT AND EXISTS "${IFC_BUILD_DIR}/ifcgeom/RelWithDebInfo/IfcGeom.lib")
        set(IFC_MODERN_BUILD TRUE)
        set(IFC_INCLUDE_DIR "${IFCOPENSHELL_ROOT}/src")
        set(IFC_LIBRARY_DIR
            "${IFC_BUILD_DIR}/ifcgeom/RelWithDebInfo"
            "${IFC_BUILD_DIR}/ifcparse/RelWithDebInfo"
            "${IFC_BUILD_DIR}/ifcgeom/kernels/RelWithDebInfo")
        file(STRINGS "${IFC_BUILD_DIR}/CMakeCache.txt" schema_cache REGEX "^SCHEMA_VERSIONS:[^=]+=")
        string(REGEX REPLACE "^SCHEMA_VERSIONS:[^=]+=" "" SCHEMA_VERSIONS "${schema_cache}")
        string(REPLACE "\\;" ";" SCHEMA_VERSIONS "${SCHEMA_VERSIONS}")
        set(IFC_LIBRARY_NAMES IfcGeom IfcParse geometry_kernel_opencascade)
        file(STRINGS "${IFC_BUILD_DIR}/CMakeCache.txt" ifc_shared_cache REGEX "^BUILD_SHARED_LIBS:BOOL=ON$")
        if(ifc_shared_cache)
            add_compile_definitions(IFC_SHARED_BUILD)
        endif()
        foreach(schema ${SCHEMA_VERSIONS})
            list(APPEND IFC_LIBRARY_NAMES "geometry_mapping_ifc${schema}")
            list(APPEND IFC_LIBRARY_DIR "${IFC_BUILD_DIR}/ifcgeom/mapping/geometry_mapping_ifc${schema}.dir/RelWithDebInfo")
        endforeach()
        string(REPLACE ";" ")(" schema_version_seq "(${SCHEMA_VERSIONS})")
        add_definitions(-DIFCOPENSHELL_08 -DSCHEMA_SEQ=${schema_version_seq})
        set(SWIG_DEFINES ${SWIG_DEFINES} -DIFCOPENSHELL_08)
        message(STATUS "Using current IfcOpenShell build; schemas: ${SCHEMA_VERSIONS}")
    endif()
endif()

include(CTest)

if(CMAKE_SIZEOF_VOID_P EQUAL 8)
    set(WIN_ARCH x64)
elseif(CMAKE_SIZEOF_VOID_P EQUAL 4)
    set(WIN_ARCH Win32)
endif()

if(UNIX)
    add_definitions(-fPIC)
endif()

set(OCC_LIBRARY_NAMES TKernel TKMath TKBRep TKGeomBase TKGeomAlgo TKG3d TKG2d TKShHealing TKTopAlgo TKMesh TKOffset
                      TKPrim TKBool TKBO TKFillet TKHLR)
                      
if(IFC_SUPPORT)
add_definitions(-DWITH_IFC)
set(SWIG_DEFINES ${SWIG_DEFINES} -DWITH_IFC)
endif()

if (USE_BUILD_SCRIPT_OUTPUT)
	if(UNIX)
		set(IFCOPENSHELL_INSTALL ${IFCOPENSHELL_ROOT}/build/Linux/x86_64/install)
    
		if(IFC_SUPPORT)
			foreach(occt_dir occt-7.3.0 occt-7.3.0p3)
				if(EXISTS "${IFCOPENSHELL_INSTALL}/${occt_dir}/")
					set(OCCT_PATH "${IFCOPENSHELL_INSTALL}/${occt_dir}/")
				endif()
			endforeach()

			set(OCC_LIBRARY_DIR  ${OCCT_PATH}/lib)
			set(OCC_INCLUDE_DIR  ${OCCT_PATH}/include/opencascade)
		endif()
	else()
		if(IFC_SUPPORT)
			set(MSVC_YEAR 2017)
			if ("${MSVC_VERSION}" STREQUAL "1900")
				set(MSVC_YEAR 2015)
			endif()
        
			file(TO_CMAKE_PATH "${IFCOPENSHELL_ROOT}" IFCOPENSHELL_ROOT)
			if (EXISTS ${IFCOPENSHELL_ROOT}/deps-vs${MSVC_YEAR}-x86-installed/oce/${WIN_ARCH}/lib)
				set(OCC_LIBRARY_DIR  ${IFCOPENSHELL_ROOT}/deps-vs${MSVC_YEAR}-x86-installed/oce/${WIN_ARCH}/lib)    
			else()
				set(OCC_LIBRARY_DIR  ${IFCOPENSHELL_ROOT}/deps-vs${MSVC_YEAR}-x86-installed/opencascade-7.3.0/win32/lib)
			endif()
                             
			set(OCC_INCLUDE_DIR  ${IFCOPENSHELL_ROOT}/deps-vs${MSVC_YEAR}-x86-installed/oce/include/oce
								 ${IFCOPENSHELL_ROOT}/deps-vs${MSVC_YEAR}-x86-installed/opencascade-7.3.0/inc)
		else()
			file(TO_CMAKE_PATH "${OCC_LIBRARY_DIR}" OCC_LIBRARY_DIR)
		endif()
    
		# set(Boost_USE_STATIC_LIBS   ON)
		set(Boost_USE_MULTITHREADED ON)

		if(USE_STATIC_MSVC_RUNTIME)
			set(Boost_USE_STATIC_RUNTIME ON)
    
			# Copied from IfcOpenShell to match compilation flags, todo detect whether necessary
			FOREACH(flag CMAKE_CXX_FLAGS CMAKE_CXX_FLAGS_DEBUG CMAKE_CXX_FLAGS_RELEASE CMAKE_CXX_FLAGS_MINSIZEREL
					CMAKE_CXX_FLAGS_RELWITHDEBINFO CMAKE_C_FLAGS CMAKE_C_FLAGS_DEBUG CMAKE_C_FLAGS_RELEASE
					CMAKE_C_FLAGS_MINSIZEREL CMAKE_C_FLAGS_RELWITHDEBINFO)
				IF(${flag} MATCHES "/MD")
					STRING(REGEX REPLACE "/MD" "/MT" ${flag} "${${flag}}")
				ENDIF()
				IF(${flag} MATCHES "/MDd")
					STRING(REGEX REPLACE "/MDd" "/MTd" ${flag} "${${flag}}")
				ENDIF()
			ENDFOREACH()
		endif()
	endif()
else()
	# user to supply:
	#  * IFCOPENSHELL_ROOT or IFC_INCLUDE_DIR
	#  * OCC_INCLUDE_DIR
	#  * OCC_LIBRARY_DIR
	#  * BOOST_ROOT
	#  * IFC_LIBRARY_DIR
	#  * (BOOST_LIBRARYDIR)
	#  * (USE_STATIC_MSVC_RUNTIME=Off)
	#  * (Boost_USE_STATIC_LIBS=On)

	if (NOT DEFINED IFC_INCLUDE_DIR)
		set (IFC_INCLUDE_DIR "${IFCOPENSHELL_ROOT}/src")
	endif()
endif()

foreach(libname ${OCC_LIBRARY_NAMES})
	unset(lib CACHE)
    find_library(lib NAMES "${libname}" PATHS "${OCC_LIBRARY_DIR}" NO_DEFAULT_PATH)
        if (lib)
                list(APPEND OCC_LIBRARIES "${lib}")
        else()
                message(WARNING "OCC library ${libname} not found in ${OCC_LIBRARY_DIR}")
		message(STATUS "${OCC_LIBRARY_DIR}")
        endif()
endforeach()

if (UNIX)
	if(NOT APPLE AND NOT EMSCRIPTEN)
		set(LIB_RT rt)
	endif()

	find_package(Threads)
	if(NOT EMSCRIPTEN)
		find_library(dl NAMES dl)
	endif()

	if(NOT APPLE)
		set(OCC_LIBRARIES -Wl,--start-group ${OCC_LIBRARIES} -Wl,--end-group)
	endif()
    
	add_definitions(-Wno-deprecated-declarations)
else()
	add_definitions(-D_SCL_SECURE_NO_WARNINGS -D_CRT_SECURE_NO_WARNINGS -D_UNICODE)    
	set(WS2_LIBRARIES ws2_32.lib)
endif()

set(BOOST_COMPONENTS regex program_options iostreams system)
# add_definitions(-DBOOST_ALL_NO_LIB)

if(IFC_SUPPORT AND USE_BUILD_SCRIPT_OUTPUT)
	if(UNIX)
		set(BOOST_ROOT       ${IFCOPENSHELL_INSTALL}/boost-1.71.0)
    
		set(IFC_INCLUDE_DIR  ${IFCOPENSHELL_ROOT}/src)
		set(IFC_LIBRARY_DIR  ${IFCOPENSHELL_INSTALL}/ifcopenshell/lib)
    
		if (${ifcopenshell_major_version} STREQUAL "0.5")
			set(ICU_LIBRARY_NAMES icuuc icudata)
			set(ICU_LIBRARY_DIR  ${IFCOPENSHELL_INSTALL}/icu-56.1/lib)
			set(ICU_INCLUDE_DIR  ${IFCOPENSHELL_INSTALL}/icu-56.1/include)
			string(REGEX REPLACE "([^;]+)" "${ICU_LIBRARY_DIR}/lib\\1.a" ICU_LIBRARIES "${ICU_LIBRARY_NAMES}")
		endif()
	else()
		set(BOOST_ROOT       ${IFCOPENSHELL_ROOT}/deps/boost_1_67_0)
		set(BOOST_LIBRARYDIR ${IFCOPENSHELL_ROOT}/deps/boost_1_67_0/stage/vs${MSVC_YEAR}-${WIN_ARCH}/lib)
	
		set(IFC_INCLUDE_DIR  ${IFCOPENSHELL_ROOT}/src)
		set(IFC_LIBRARY_DIR  ${IFCOPENSHELL_ROOT}/build-vs${MSVC_YEAR}-x86/${CMAKE_BUILD_TYPE})
    
		if (${ifcopenshell_major_version} STREQUAL "0.5")
			set(ICU_LIBRARY_NAMES icuuc icudt)
			set(ICU_LIBRARY_DIR  ${IFCOPENSHELL_ROOT}/deps-vs${MSVC_YEAR}-x86-installed/icu/lib)
			set(ICU_INCLUDE_DIR  ${IFCOPENSHELL_ROOT}/deps-vs${MSVC_YEAR}-x86-installed/icu/include)
			string(REGEX REPLACE "([^;]+)" "${ICU_LIBRARY_DIR}/\\1.lib" ICU_LIBRARIES "${ICU_LIBRARY_NAMES}")
		endif()
	endif()
endif()

if (IFC_SUPPORT AND NOT IFC_MODERN_BUILD)
	# Find IfcOpenShell version, v0.6.0 does not have the IfcSchema namespace anymore
	file(READ "${IFC_INCLUDE_DIR}/ifcparse/IfcParse.h" header)
	string(REGEX MATCH "#define IFCOPENSHELL_VERSION \"[0-9a-zA-Z\\.\\-]+\"" ifcopenshell_version "${header}")
	string(REGEX MATCH "[0-9]\\.[0-9]" ifcopenshell_major_version "${ifcopenshell_version}")
	if(NOT ifcopenshell_major_version AND EXISTS "${IFC_INCLUDE_DIR}/ifcgeom/Iterator.h")
		set(ifcopenshell_major_version "0.8")
	endif()
	message(STATUS "IfcOpenShell version ${ifcopenshell_major_version}")

	if (${ifcopenshell_major_version} STREQUAL "0.5")
		set(IFC_LIBRARY_NAMES IfcGeom IfcParse)
		add_definitions("-DIFCOPENSHELL_05")
		set(SWIG_DEFINES ${SWIG_DEFINES} -DIFCOPENSHELL_05)
	else()
		if(${ifcopenshell_major_version} STREQUAL "0.7" OR
			${ifcopenshell_major_version} STREQUAL "0.8")

			if(${ifcopenshell_major_version} STREQUAL "0.8")
				add_definitions("-DIFCOPENSHELL_08")
			else()
				add_definitions("-DIFCOPENSHELL_07")
			endif()
			
			if(ifcopenshell_major_version STREQUAL "0.8")
				list(APPEND SWIG_DEFINES -DIFCOPENSHELL_08)
			else()
				list(APPEND SWIG_DEFINES -DIFCOPENSHELL_07)
			endif()

			IF(MSVC)
				# warning due to virtual inheritance
				ADD_DEFINITIONS(-wd4250)
				# warning due to select definitions in the schema being redundant
				ADD_DEFINITIONS(-wd4584)
			endif()
		endif()

		if (${ifcopenshell_major_version} STREQUAL "0.8")
			file(GLOB geomlibfiles ${IFC_LIBRARY_DIR}/${CMAKE_SHARED_LIBRARY_PREFIX}geometry_mapping_*)
			foreach(file ${geomlibfiles})
				get_filename_component(file_we ${file} NAME_WE)
				string(REPLACE "${CMAKE_SHARED_LIBRARY_PREFIX}geometry_mapping_ifc" "" schema_name ${file_we})
				list(APPEND SCHEMA_VERSIONS ${schema_name})
			endforeach()
			if(NOT geomlibfiles)
				# Recent shared SDKs embed mapping object libraries into IfcGeom.
				set(IFC_EMBEDDED_MAPPINGS TRUE)
				set(ifc_config "${IFC_LIBRARY_DIR}/cmake/IfcOpenShell/IfcOpenShellConfig.cmake")
				if(NOT SCHEMA_VERSIONS AND EXISTS "${ifc_config}")
					file(STRINGS "${ifc_config}" schema_metadata REGEX "^set\\(IFCOPENSHELL_SCHEMA_VERSIONS ")
					string(REGEX REPLACE "^set\\(IFCOPENSHELL_SCHEMA_VERSIONS[ \t]+([^)]*)\\).*$" "\\1" SCHEMA_VERSIONS "${schema_metadata}")
					string(REPLACE "\\;" ";" SCHEMA_VERSIONS "${SCHEMA_VERSIONS}")
				endif()
				if(NOT SCHEMA_VERSIONS)
					message(FATAL_ERROR "Set SCHEMA_VERSIONS for this IfcOpenShell SDK with embedded mappings")
				endif()
			endif()
			file(GLOB geomlibfiles ${IFC_LIBRARY_DIR}/${CMAKE_SHARED_LIBRARY_PREFIX}geometry_kernel_*)
			foreach(file ${geomlibfiles})
				get_filename_component(file_we ${file} NAME_WE)
				string(REPLACE "${CMAKE_SHARED_LIBRARY_PREFIX}" "" file_we_wp ${file_we})
				if ("${file_we_wp}" STREQUAL "geometry_kernel_cgal")
					find_library(libGMP NAMES gmp mpir PATHS ${GMP_LIBRARY_DIR} NO_DEFAULT_PATH)
					find_library(libMPFR NAMES mpfr PATHS ${MPFR_LIBRARY_DIR} NO_DEFAULT_PATH)
					if(NOT libGMP)
						message(FATAL_ERROR "Unable to find GMP library files, aborting")
					endif()
					if(NOT libMPFR)
						message(FATAL_ERROR "Unable to find MPFR library files, aborting")
					endif()

					list(APPEND CGAL_LIBRARIES "${libMPFR}")
					list(APPEND CGAL_LIBRARIES "${libGMP}")
				endif()
				list(APPEND IFC_LIBRARY_NAMES "${file_we_wp}")
			endforeach()
		else()
			file(GLOB geomlibfiles ${IFC_LIBRARY_DIR}/${CMAKE_SHARED_LIBRARY_PREFIX}IfcGeom_*)
			foreach(file ${geomlibfiles})
				get_filename_component(file_we ${file} NAME_WE)
				string(REPLACE "${CMAKE_SHARED_LIBRARY_PREFIX}IfcGeom_ifc" "" schema_name ${file_we})
				list(APPEND SCHEMA_VERSIONS ${schema_name})
			endforeach()
		endif()

		list(REMOVE_DUPLICATES SCHEMA_VERSIONS)
		list(REMOVE_DUPLICATES IFC_LIBRARY_NAMES)
		string(REPLACE ";" ")(" schema_version_seq "(${SCHEMA_VERSIONS})")
		add_definitions(-DSCHEMA_SEQ=${schema_version_seq})
		list(APPEND IFC_LIBRARY_NAMES IfcGeom)
		foreach(schema_name ${SCHEMA_VERSIONS})
			message(STATUS "Detected schema ifc${schema_name}")
			if (${ifcopenshell_major_version} STREQUAL "0.8")
				if(NOT IFC_EMBEDDED_MAPPINGS)
					list(APPEND IFC_LIBRARY_NAMES geometry_mapping_ifc${schema_name})
				endif()
			else()
				list(APPEND IFC_LIBRARY_NAMES IfcGeom_ifc${schema_name})
			endif()
		endforeach()
		list(APPEND IFC_LIBRARY_NAMES IfcParse)
	endif()
endif()

if (UNIX)
	set(IFC_LIBRARY_NAMES ${IFC_LIBRARY_NAMES} ${IFC_LIBRARY_NAMES} ${IFC_LIBRARY_NAMES} ${IFC_LIBRARY_NAMES})
endif()

foreach(libname ${IFC_LIBRARY_NAMES})
	unset(lib CACHE)
	message("Looking for ${libname} in ${IFC_LIBRARY_DIR}")
    find_library(lib NAMES "${libname}" PATHS ${IFC_LIBRARY_DIR} NO_DEFAULT_PATH)
	if (lib)
		list(APPEND IFC_LIBRARIES "${lib}")
	else()
		message(FATAL_ERROR "IfcOpenShell library ${libname} not found in ${IFC_LIBRARY_DIR}")
	endif()
endforeach()

find_package(Boost REQUIRED COMPONENTS ${BOOST_COMPONENTS})

message(STATUS "Boost include files found in ${Boost_INCLUDE_DIRS}")
message(STATUS "Boost libraries found in ${Boost_LIBRARY_DIRS}")

if(BOOST_HEADER_ROOT)
    include_directories(BEFORE "${BOOST_HEADER_ROOT}")
endif()
if(OCCT_HEADER_ROOT)
    include_directories(BEFORE "${OCCT_HEADER_ROOT}")
endif()
include_directories(${IFC_INCLUDE_DIR} ${OCC_INCLUDE_DIR} ${Boost_INCLUDE_DIRS} ${EIGEN_INCLUDE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/eigen)
link_directories(${Boost_LIBRARY_DIRS})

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

set(LIBVOXELIZER_HEADER_FILES progress_writer.h dim3.h sweep.h shift.h collapse.h edge_detect.h fill_gaps.h offset.h polyfill.h resample.h storage.h voxel_chunk.h writer.h factory.h processor.h volume.h voxelizer.h traversal.h memoized_traversal.h lru_cache.h util.h json_logger.h)
list(APPEND LIBVOXELIZER_HEADER_FILES voxel_triangles.h triangle_voxelizer.h voxelizer_options.h hierarchical_traversal.h backend_plugin.h binary_buffer.h indexed_geometry.h)
set(LIBVOXELIZER_SOURCE_FILES tribox3.cpp polyfill.cpp progress_writer.cpp storage.cpp factory.cpp json_logger.cpp backend_loader.cpp triangle_voxelizer.cpp voxel_triangles.cpp hierarchical_traversal.cpp indexed_geometry.cpp)
set(VOXEL_LIBRARY_KIND SHARED)
if(EMSCRIPTEN)
    set(VOXEL_LIBRARY_KIND STATIC)
    list(REMOVE_ITEM LIBVOXELIZER_SOURCE_FILES backend_loader.cpp)
    list(APPEND LIBVOXELIZER_SOURCE_FILES wasm/backend_loader.cpp)
endif()
add_library(libvoxel ${VOXEL_LIBRARY_KIND} ${LIBVOXELIZER_HEADER_FILES} ${LIBVOXELIZER_SOURCE_FILES})
set_target_properties(libvoxel PROPERTIES OUTPUT_NAME voxel WINDOWS_EXPORT_ALL_SYMBOLS ON)
# CPU and CUDA installations intentionally have separate CMake scopes: importing
# a CUDA-enabled RAJA must never add CUDA requirements to the CPU distribution.
find_package(RAJA 2026.07 CONFIG REQUIRED)
if(RAJA_ENABLE_CUDA OR ENABLE_CUDA)
    message(FATAL_ERROR "The core requires CPU-only RAJA; build plugins/cuda separately with CUDA-enabled RAJA")
endif()
add_library(voxel_cpu_executor STATIC raja_voxelizer.cpp)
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

target_include_directories(libvoxel PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
    $<INSTALL_INTERFACE:include/voxel>)
target_link_libraries(libvoxel PUBLIC ${IFC_LIBRARIES} ${ICU_LIBRARIES} ${Boost_LIBRARIES} ${BCRYPT_LIBRARIES} ${OCC_LIBRARIES} ${CGAL_LIBRARIES} ${LIB_RT} ${dl} ${CMAKE_THREAD_LIBS_INIT} ${WS2_LIBRARIES})

set(LIBVOXEC_HEADER_FILES voxelfile.h voxec.h)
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
foreach(filename ${test_filenames})
    get_filename_component(test_name ${filename} NAME_WE)
    if(test_name STREQUAL "test_memmap")
        continue() # Memory-mapped top-level storage is no longer supported.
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
    if ("${test_name}" MATCHES "parser|static_storage|indexed_geometry")
    SET(libvoxec_IF_USED libvoxec)
    endif()
    target_link_libraries("${test_name}" gtest_main libvoxel ${libvoxec_IF_USED} ${IFC_LIBRARIES} ${ICU_LIBRARIES} ${Boost_LIBRARIES} ${OCC_LIBRARIES} ${LIB_RT} ${dl} ${CMAKE_THREAD_LIBS_INIT})
    add_test(NAME "${test_name}" COMMAND "${test_name}")
    set_tests_properties("${test_name}" PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/test-work")
    if(IFC_MODERN_BUILD AND NOT "2x3" IN_LIST SCHEMA_VERSIONS
       AND test_name MATCHES "^(test_parser_assert|test_parser_prop_filter|test_space_ids)$")
        # These integration fixtures are IFC2X3; do not report them as passing
        # when the supplied dependency was compiled without that schema.
        set_tests_properties("${test_name}" PROPERTIES DISABLED TRUE)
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
