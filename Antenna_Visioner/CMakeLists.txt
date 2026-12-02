cmake_minimum_required(VERSION 3.10)
project(Antenna_Visioner LANGUAGES C CXX)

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
set(RKNN_ROOT "${THIRD_PARTY}/rknpu2" CACHE PATH "RKNN SDK")
set(HIKVISION_ROOT "${THIRD_PARTY}/libhikvision" CACHE PATH "MVS SDK")
set(OPENCV_ROOT "${THIRD_PARTY}/opencv" CACHE PATH "OpenCV SDK")
set(RGA_ROOT "${THIRD_PARTY}/librga" CACHE PATH "RGA SDK")

if(NOT TARGET rga_image_utils)
    add_subdirectory(../rga_validation rga_validation_build EXCLUDE_FROM_ALL)
endif()
if(NOT TARGET USB_HikCamera_lib)
    add_subdirectory(../USB_HikCamera camera_build)
endif()

add_library(Antenna_Visioner_lib STATIC
    src/Antenna_visioner.cpp src/postprocess.cc src/yolov8_zero_copy.cc)
target_compile_definitions(Antenna_Visioner_lib PUBLIC ZERO_COPY)
if(TARGET_SOC STREQUAL "rk3588")
    target_compile_definitions(Antenna_Visioner_lib PRIVATE RKNN_INPUT_DMA32)
endif()
target_include_directories(Antenna_Visioner_lib PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${RKNN_ROOT}/include"
)
target_link_libraries(Antenna_Visioner_lib PUBLIC
    USB_HikCamera_lib rga_image_utils "${RKNN_ROOT}/lib/librknnrt.so")

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    add_executable(Antenna_Visioner_demo src/test_demo.cpp)
    target_link_libraries(Antenna_Visioner_demo PRIVATE
        Antenna_Visioner_lib "${OPENCV_ROOT}/lib/libopencv_imgcodecs.so")
    set_target_properties(Antenna_Visioner_demo PROPERTIES
        INSTALL_RPATH "\$ORIGIN/lib;\$ORIGIN/lib/ThirdParty"
        LINK_FLAGS "-Wl,-rpath-link,${HIKVISION_ROOT}/lib -Wl,-rpath-link,${HIKVISION_ROOT}/lib/ThirdParty -Wl,-rpath-link,${OPENCV_ROOT}/lib")

    set(MODEL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/model/yolov8")
    if(TARGET_SOC STREQUAL "rk3588")
        set(ANTENNA_MODEL "${MODEL_DIR}/best_rk3588.rknn")
        install(FILES "${RGA_ROOT}/lib/librga.so" DESTINATION lib)
    else()
        set(ANTENNA_MODEL "${MODEL_DIR}/best.rknn")
    endif()
    install(TARGETS Antenna_Visioner_lib ARCHIVE DESTINATION lib)
    install(TARGETS Antenna_Visioner_demo RUNTIME DESTINATION .)
    install(FILES "${ANTENNA_MODEL}" DESTINATION yolov8_model RENAME best.rknn)
    install(FILES "${MODEL_DIR}/antenna.txt" "${MODEL_DIR}/antenna.jpg" DESTINATION yolov8_model)
    install(FILES "${RKNN_ROOT}/lib/librknnrt.so" DESTINATION lib)
    install(DIRECTORY "${HIKVISION_ROOT}/lib/" DESTINATION lib)
    install(DIRECTORY "${OPENCV_ROOT}/lib/" DESTINATION lib
        FILES_MATCHING PATTERN "libopencv_core.so*" PATTERN "libopencv_imgproc.so*" PATTERN "libopencv_imgcodecs.so*")
endif()
