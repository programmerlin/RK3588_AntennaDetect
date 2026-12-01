cmake_minimum_required(VERSION 3.10)
project(rga_validation LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(NOT TARGET_SOC STREQUAL "rk3568" AND NOT TARGET_SOC STREQUAL "rk3588")
    message(FATAL_ERROR "Unsupported TARGET_SOC: ${TARGET_SOC}")
endif()

set(THIRD_PARTY "${CMAKE_CURRENT_SOURCE_DIR}/../3rdparty")
set(RGA_ROOT "${THIRD_PARTY}/librga" CACHE PATH "RGA library and headers")
set(JPEG_ROOT "${THIRD_PARTY}/jpeg_turbo" CACHE PATH "JPEG library and headers")

if(TARGET_SOC STREQUAL "rk3568")
    set(RGA_LINK_LIBRARY "${RGA_ROOT}/lib/librga.a")
else()
    set(RGA_LINK_LIBRARY "${RGA_ROOT}/lib/librga.so")
endif()

if(NOT TARGET dma_buffer_pool_lib)
    add_subdirectory(../dma_buffer_pool dma_pool)
endif()
find_package(Threads REQUIRED)

add_library(rga_image_utils STATIC
    ${THIRD_PARTY}/utils/image_utils.c
    ${THIRD_PARTY}/utils/file_utils.c
)
target_include_directories(rga_image_utils PUBLIC
    "${THIRD_PARTY}/utils"
    "${RGA_ROOT}/include"
)
target_include_directories(rga_image_utils PRIVATE
    "${THIRD_PARTY}/stb_image"
    "${JPEG_ROOT}/include"
)
target_link_libraries(rga_image_utils PUBLIC
    "${RGA_LINK_LIBRARY}"
    "${JPEG_ROOT}/lib/libturbojpeg.a"
    Threads::Threads
    dl
    m
)
if(TARGET_SOC STREQUAL "rk3588")
    target_compile_definitions(rga_image_utils PRIVATE LIBRGA_IM2D_HANDLE)
endif()

add_executable(rga_smoke tests/rga_smoke.cpp)
target_compile_definitions(rga_smoke PRIVATE RGA_TARGET_SOC="${TARGET_SOC}")
target_link_libraries(rga_smoke PRIVATE rga_image_utils dma_buffer_pool_lib)
set_target_properties(rga_smoke PROPERTIES INSTALL_RPATH "\$ORIGIN/lib")

install(TARGETS rga_smoke RUNTIME DESTINATION .)
if(TARGET_SOC STREQUAL "rk3588")
    install(FILES "${RGA_ROOT}/lib/librga.so" DESTINATION lib)
endif()
