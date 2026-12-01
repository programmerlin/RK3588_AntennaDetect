cmake_minimum_required(VERSION 3.10)

project(dma_buffer_pool LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT TARGET_SOC)
    set(TARGET_SOC rk3568)
endif()
if(NOT TARGET_SOC STREQUAL "rk3568" AND NOT TARGET_SOC STREQUAL "rk3588")
    message(FATAL_ERROR "Unsupported TARGET_SOC: ${TARGET_SOC}")
endif()

if(NOT TARGET allocator_obj)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../3rdparty/allocator allocator.out)
endif()

find_package(Threads REQUIRED)
add_library(dma_buffer_pool_lib STATIC src/dma_buffer_pool.cpp)
target_include_directories(dma_buffer_pool_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(dma_buffer_pool_lib PUBLIC allocator_obj Threads::Threads)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
        set(CMAKE_INSTALL_PREFIX "${CMAKE_CURRENT_SOURCE_DIR}/install/${TARGET_SOC}")
    endif()

    add_executable(dma_pool_smoke tests/dma_pool_smoke.cpp)
    target_link_libraries(dma_pool_smoke PRIVATE dma_buffer_pool_lib)
    target_compile_definitions(dma_pool_smoke PRIVATE DMA_TARGET_SOC="${TARGET_SOC}")

    add_executable(dma_pool_logic_test tests/dma_pool_logic_test.cpp src/dma_buffer_pool.cpp)
    target_include_directories(dma_pool_logic_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/../3rdparty/allocator/include
    )
    target_link_libraries(dma_pool_logic_test PRIVATE Threads::Threads)

    enable_testing()
    add_test(NAME dma_pool_logic_test COMMAND dma_pool_logic_test)

    install(TARGETS allocator_obj dma_buffer_pool_lib ARCHIVE DESTINATION lib)
    install(TARGETS dma_pool_smoke dma_pool_logic_test RUNTIME DESTINATION .)
    install(DIRECTORY include/ DESTINATION include)
    install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../3rdparty/allocator/include/dma_alloc.h DESTINATION include)
endif()
