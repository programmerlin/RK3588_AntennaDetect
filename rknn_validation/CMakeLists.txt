cmake_minimum_required(VERSION 3.10)
project(rknn_validation LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT TARGET_SOC STREQUAL "rk3568" AND NOT TARGET_SOC STREQUAL "rk3588")
    message(FATAL_ERROR "Unsupported TARGET_SOC: ${TARGET_SOC}")
endif()

set(RKNN_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../3rdparty/rknpu2" CACHE PATH "RKNN SDK")
add_subdirectory(../rga_validation rga_validation_build EXCLUDE_FROM_ALL)
add_executable(rknn_probe tests/rknn_probe.cpp)
target_include_directories(rknn_probe PRIVATE "${RKNN_ROOT}/include")
target_link_libraries(rknn_probe PRIVATE "${RKNN_ROOT}/lib/librknnrt.so")
set_target_properties(rknn_probe PROPERTIES INSTALL_RPATH "\$ORIGIN/lib")
install(TARGETS rknn_probe RUNTIME DESTINATION .)
install(FILES "${RKNN_ROOT}/lib/librknnrt.so" DESTINATION lib)

add_executable(antenna_static_test
    tests/antenna_static_test.cpp
    ../Antenna_Visioner/src/yolov8_zero_copy.cc
    ../Antenna_Visioner/src/postprocess.cc
)
target_compile_definitions(antenna_static_test PRIVATE ZERO_COPY)
if(TARGET_SOC STREQUAL "rk3588")
    target_compile_definitions(antenna_static_test PRIVATE RKNN_INPUT_DMA32)
endif()
target_include_directories(antenna_static_test PRIVATE
    "${RKNN_ROOT}/include"
    "../Antenna_Visioner/include"
)
target_link_libraries(antenna_static_test PRIVATE
    rga_image_utils dma_buffer_pool_lib "${RKNN_ROOT}/lib/librknnrt.so"
)
set_target_properties(antenna_static_test PROPERTIES INSTALL_RPATH "\$ORIGIN/lib")
install(TARGETS antenna_static_test RUNTIME DESTINATION .)
if(TARGET_SOC STREQUAL "rk3588")
    install(FILES "${RGA_ROOT}/lib/librga.so" DESTINATION lib)
endif()
