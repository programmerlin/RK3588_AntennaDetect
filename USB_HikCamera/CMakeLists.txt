cmake_minimum_required(VERSION 3.10)

project(HikCamera LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT TARGET_SOC)
    set(TARGET_SOC rk3568)
endif()
if(NOT TARGET_SOC STREQUAL "rk3568" AND NOT TARGET_SOC STREQUAL "rk3588")
    message(FATAL_ERROR "Unsupported TARGET_SOC: ${TARGET_SOC}")
endif()
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR AND CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${CMAKE_CURRENT_SOURCE_DIR}/install/${TARGET_SOC}")
endif()

set(THIRD_PARTY "${CMAKE_CURRENT_SOURCE_DIR}/../3rdparty")
set(HIKVISION_ROOT "${THIRD_PARTY}/libhikvision" CACHE PATH "MVS SDK")
set(OPENCV_ROOT "${THIRD_PARTY}/opencv" CACHE PATH "OpenCV SDK")
set(RGA_ROOT "${THIRD_PARTY}/librga" CACHE PATH "RGA SDK")
if(TARGET_SOC STREQUAL "rk3568")
    set(RGA_LINK_LIBRARY "${RGA_ROOT}/lib/librga.a")
else()
    set(RGA_LINK_LIBRARY "${RGA_ROOT}/lib/librga.so")
endif()

if(NOT TARGET dma_buffer_pool_lib)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../dma_buffer_pool ${CMAKE_CURRENT_BINARY_DIR}/dma_build)
endif()

add_library(USB_HikCamera_lib STATIC src/HikCamera.cpp)

target_include_directories(USB_HikCamera_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    "${HIKVISION_ROOT}/include"
    "${OPENCV_ROOT}/include"
    "${RGA_ROOT}/include"
)

find_package(Threads REQUIRED)

target_link_libraries(USB_HikCamera_lib PUBLIC
    "${HIKVISION_ROOT}/lib/libMvCameraControl.so"
    "${OPENCV_ROOT}/lib/libopencv_imgproc.so"
    "${OPENCV_ROOT}/lib/libopencv_core.so"
    "${RGA_LINK_LIBRARY}"
    Threads::Threads
    dma_buffer_pool_lib
    dl
    m
)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    add_executable(usb_hikvisioner_demo src/test_demo.cpp)
    target_link_libraries(usb_hikvisioner_demo PRIVATE
        USB_HikCamera_lib "${OPENCV_ROOT}/lib/libopencv_imgcodecs.so")
    add_executable(hik_camera_smoke tests/hik_camera_smoke.cpp)
    target_link_libraries(hik_camera_smoke PRIVATE
        USB_HikCamera_lib "${OPENCV_ROOT}/lib/libopencv_imgcodecs.so")
    foreach(target usb_hikvisioner_demo hik_camera_smoke)
        set_target_properties(${target} PROPERTIES
            INSTALL_RPATH "\$ORIGIN/lib;\$ORIGIN/lib/ThirdParty"
            LINK_FLAGS "-Wl,-rpath-link,${HIKVISION_ROOT}/lib -Wl,-rpath-link,${HIKVISION_ROOT}/lib/ThirdParty -Wl,-rpath-link,${OPENCV_ROOT}/lib")
    endforeach()
    install(TARGETS USB_HikCamera_lib ARCHIVE DESTINATION lib)
    install(TARGETS usb_hikvisioner_demo hik_camera_smoke RUNTIME DESTINATION .)
    install(DIRECTORY "${HIKVISION_ROOT}/lib/" DESTINATION lib)
    install(DIRECTORY "${OPENCV_ROOT}/lib/" DESTINATION lib
        FILES_MATCHING PATTERN "libopencv_core.so*" PATTERN "libopencv_imgproc.so*" PATTERN "libopencv_imgcodecs.so*")
    if(TARGET_SOC STREQUAL "rk3588")
        install(FILES "${RGA_LINK_LIBRARY}" DESTINATION lib)
    endif()
endif()
