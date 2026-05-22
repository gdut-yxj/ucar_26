cmake_minimum_required(VERSION 3.15)

project(rknn_model_zoo_utils)

add_library(fileutils STATIC
    file_utils.c
)
target_include_directories(fileutils PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

add_library(imagedrawing STATIC
    image_drawing.c
)
target_include_directories(imagedrawing PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# add_definitions(-DLIBRGA_IM2D_HANDLE)
# rga
set(RGA_LIB /home/YOLOvx/02_yolov5_npu_camera/include/rga/lib/librga.so)
include_directories(/home/YOLOvx/02_yolov5_npu_camera/include/rga/include)

# stb
include_directories(/home/YOLOvx/02_yolov5_npu_camera/include/stb)

# jpeg_turbo
set(JPEG_TURBO_LIB /home/YOLOvx/02_yolov5_npu_camera/include/jpeg_turbo/lib/libturbojpeg.a)
include_directories(/home/YOLOvx/02_yolov5_npu_camera/include/jpeg_turbo/include)




add_library(imageutils STATIC
    image_utils.c
)
target_include_directories(imageutils PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(imageutils
    ${LIBJPEG}
    ${LIBRGA}
)

target_include_directories(imageutils PUBLIC
    ${STB_INCLUDES}
    ${LIBJPEG_INCLUDES}
    ${LIBRGA_INCLUDES}
)