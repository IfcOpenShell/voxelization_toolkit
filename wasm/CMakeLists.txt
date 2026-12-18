if(NOT EMSCRIPTEN)
    message(FATAL_ERROR "The handwritten WASM bindings require the Emscripten toolchain")
endif()
if(IFC_SUPPORT OR OCCT_SUPPORT)
    message(FATAL_ERROR "OCCT and IfcOpenShell are intentionally excluded from WASM")
endif()
add_executable(voxec_wasm bindings.cpp)
target_link_libraries(voxec_wasm PRIVATE libvoxec)
target_include_directories(voxec_wasm PRIVATE "${VOXEL_WASM_JSON_INCLUDE_DIR}")
set_target_properties(voxec_wasm PROPERTIES SUFFIX .mjs)
target_link_options(voxec_wasm PRIVATE
    --no-entry -fexceptions
    "-sDISABLE_EXCEPTION_CATCHING=0"
    "-sMODULARIZE=1" "-sEXPORT_ES6=1" "-sEXPORT_NAME=createVoxelModule"
    "-sENVIRONMENT=web,node" "-sALLOW_MEMORY_GROWTH=1" "-sINITIAL_MEMORY=67108864"
    "-sFORCE_FILESYSTEM=1"
    "-sEXPORTED_FUNCTIONS=['_malloc','_free','_voxec_commands','_voxec_invoke','_voxec_buffer_create','_voxec_last_error','_voxec_release','_voxec_live_handles','_voxec_grid_info','_voxec_grid_get','_voxec_grid_has_chunk','_voxec_grid_normal_samples','_voxec_grid_values_at','_voxec_grid_get_domain','_voxec_grid_get_domain_chunked','_voxec_grid_domain_chunk_count','_voxec_grid_index','_voxec_grid_index_chunked']"
    "-sEXPORTED_RUNTIME_METHODS=['UTF8ToString','HEAPU8','FS']")
