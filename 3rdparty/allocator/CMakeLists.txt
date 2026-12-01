add_library(allocator_obj STATIC
    ${CMAKE_CURRENT_SOURCE_DIR}/dma_alloc.cpp
)

target_include_directories(allocator_obj PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../libdrm/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../libdrm/include/libdrm
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
