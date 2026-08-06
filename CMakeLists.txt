cmake_minimum_required(VERSION 3.16)
project(FayCapture VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs features2d calib3d video dnn)

set(FAYS_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../FaysSense_VI_Kit_Release-v3.9.0"
    CACHE PATH "Path to FaysSense VIKit SDK")
option(FAY_ENABLE_BASALT "Build the Basalt VIO adapter" OFF)
set(BASALT_ROOT "/home/admin/basalt-monado" CACHE PATH "Basalt/Monado source root")
option(FAY_ENABLE_RKNN "Build RKNN hand tracking tools" OFF)
option(FAY_ENABLE_ORB_SLAM3 "Build the ORB-SLAM3 VIO adapter" OFF)
set(ORB_SLAM3_ROOT "/home/admin/ORB_SLAM3" CACHE PATH "ORB-SLAM3 source root")
set(PANGOLIN_ROOT "/home/admin/Pangolin-v0.6" CACHE PATH "Pangolin v0.6 source root")

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    set(FAYS_ARCH aarch64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
    set(FAYS_ARCH x86_64)
else()
    message(FATAL_ERROR "Unsupported processor: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

if(FAY_ENABLE_RKNN)
    find_path(RKNN_INCLUDE_DIR rknn_api.h PATHS /usr/include /usr/local/include REQUIRED)
    find_library(RKNN_RUNTIME_LIBRARY NAMES rknnrt PATHS /usr/lib /usr/local/lib REQUIRED)
    add_executable(fay_rknn_inspect src/rknn_inspect.cpp)
    target_include_directories(fay_rknn_inspect PRIVATE "${RKNN_INCLUDE_DIR}")
    target_link_libraries(fay_rknn_inspect PRIVATE "${RKNN_RUNTIME_LIBRARY}")
    target_compile_options(fay_rknn_inspect PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)

endif()

if(FAY_ENABLE_ORB_SLAM3)
    find_package(Eigen3 REQUIRED)
    find_package(OpenGL REQUIRED)
    find_package(GLEW REQUIRED)
    find_path(ORB_SLAM3_INCLUDE_DIR System.h
        PATHS "${ORB_SLAM3_ROOT}/include" NO_DEFAULT_PATH REQUIRED)
    find_path(ORB_SLAM3_SOPHUS_INCLUDE_DIR sophus/se3.hpp
        PATHS "${ORB_SLAM3_ROOT}/Thirdparty/Sophus" NO_DEFAULT_PATH REQUIRED)
    find_path(PANGOLIN_INCLUDE_DIR pangolin/pangolin.h
        PATHS "${PANGOLIN_ROOT}/include" NO_DEFAULT_PATH REQUIRED)
    find_path(PANGOLIN_GENERATED_INCLUDE_DIR pangolin/config.h
        PATHS "${PANGOLIN_ROOT}/build/src/include" NO_DEFAULT_PATH REQUIRED)
    find_library(PANGOLIN_LIBRARY NAMES pangolin
        PATHS "${PANGOLIN_ROOT}/build/src" NO_DEFAULT_PATH REQUIRED)
    find_library(ORB_SLAM3_LIBRARY NAMES ORB_SLAM3
        PATHS "${ORB_SLAM3_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)
    find_library(ORB_SLAM3_DBOW2_LIBRARY NAMES DBoW2
        PATHS "${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib" NO_DEFAULT_PATH REQUIRED)
    find_library(ORB_SLAM3_G2O_LIBRARY NAMES g2o
        PATHS "${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib" NO_DEFAULT_PATH REQUIRED)

    add_executable(fay_vio_orbslam3 src/vio_orbslam3.cpp src/vio_input_shm.cpp)
    target_include_directories(fay_vio_orbslam3 PRIVATE
        include "${FAYS_SDK_ROOT}/include" "${ORB_SLAM3_ROOT}" "${ORB_SLAM3_INCLUDE_DIR}"
        "${ORB_SLAM3_SOPHUS_INCLUDE_DIR}"
        "${PANGOLIN_INCLUDE_DIR}" "${PANGOLIN_GENERATED_INCLUDE_DIR}"
        "${ORB_SLAM3_ROOT}/include/CameraModels" "${ORB_SLAM3_ROOT}/Thirdparty/DBoW2"
        "${ORB_SLAM3_ROOT}/Thirdparty/g2o"
    )
    target_link_libraries(fay_vio_orbslam3 PRIVATE
        Threads::Threads Eigen3::Eigen "${ORB_SLAM3_LIBRARY}" "${ORB_SLAM3_DBOW2_LIBRARY}"
        "${ORB_SLAM3_G2O_LIBRARY}" "${PANGOLIN_LIBRARY}" OpenGL::GL GLEW::GLEW ${OpenCV_LIBS}
    )
    target_compile_options(fay_vio_orbslam3 PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
    set_target_properties(fay_vio_orbslam3 PROPERTIES
        BUILD_RPATH "${ORB_SLAM3_ROOT}/lib;${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib;${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib;${PANGOLIN_ROOT}/build/src"
        INSTALL_RPATH "${ORB_SLAM3_ROOT}/lib;${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib;${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib;${PANGOLIN_ROOT}/build/src"
    )
endif()

set(FAYS_VIKIT_LIB_DIR "${FAYS_SDK_ROOT}/lib/fays_atrak/${FAYS_ARCH}/Release")
set(FAYS_FT602_DIR "${FAYS_SDK_ROOT}/thirdparty/ft602-linux-${FAYS_ARCH}")

find_library(FAYS_VIKIT_LIBRARY NAMES fays_vikit
    PATHS "${FAYS_VIKIT_LIB_DIR}" NO_DEFAULT_PATH REQUIRED)
find_library(FAYS_FT602_LIBRARY NAMES ft602
    PATHS "${FAYS_FT602_DIR}" NO_DEFAULT_PATH REQUIRED)
find_library(FAYS_DEPTH_LIBRARY NAMES fayssense_aikit_depth
    PATHS "${FAYS_VIKIT_LIB_DIR}" NO_DEFAULT_PATH REQUIRED)

add_library(fay_capture_depth_sdk INTERFACE)
target_include_directories(fay_capture_depth_sdk INTERFACE "${FAYS_SDK_ROOT}/include")
target_link_libraries(fay_capture_depth_sdk INTERFACE
    "${FAYS_DEPTH_LIBRARY}"
    "${FAYS_VIKIT_LIBRARY}"
    ${OpenCV_LIBS}
)

add_executable(fay_capture
    src/main.cpp
    src/control_server.cpp
    src/capture_service.cpp
    src/recorder.cpp
    src/ffv1_encoder.cpp
    src/mpp_encoder.cpp
    src/preview_shm.cpp
    src/vio_input_shm.cpp
)

add_executable(fay_preview
    src/preview_server.cpp
    src/preview_shm.cpp
    src/vio_input_shm.cpp
    src/stereo_rectifier.cpp
)

add_executable(fay_algorithm_supervisor
    src/algorithm_supervisor.cpp
    src/control_server.cpp
)

add_executable(fay_preview_publish_image
    tools/preview_publish_image.cpp
    src/preview_shm.cpp
)

add_executable(fay_vio_lk_pnp
    src/vio_lk_pnp.cpp
    src/vio_input_shm.cpp
)

add_executable(fay_hand_tracker
    src/hand_tracker.cpp
    src/hand_model.cpp
    src/preview_shm.cpp
    src/stereo_rectifier.cpp
)

target_include_directories(fay_capture PRIVATE
    include
    "${FAYS_SDK_ROOT}/include"
    "${FAYS_FT602_DIR}"
)

target_link_libraries(fay_capture PRIVATE
    Threads::Threads
    "${FAYS_VIKIT_LIBRARY}"
    "${FAYS_FT602_LIBRARY}"
    ${OpenCV_LIBS}
)

target_include_directories(fay_preview PRIVATE
    include
    "${FAYS_SDK_ROOT}/include"
)
target_link_libraries(fay_preview PRIVATE
    Threads::Threads
    ${OpenCV_LIBS}
)
target_include_directories(fay_algorithm_supervisor PRIVATE include)
target_link_libraries(fay_algorithm_supervisor PRIVATE Threads::Threads)
target_include_directories(fay_preview_publish_image PRIVATE
    include "${FAYS_SDK_ROOT}/include")
target_link_libraries(fay_preview_publish_image PRIVATE ${OpenCV_LIBS})
target_compile_options(fay_preview_publish_image PRIVATE
    -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
target_include_directories(fay_vio_lk_pnp PRIVATE
    include
    "${FAYS_SDK_ROOT}/include"
)
target_link_libraries(fay_vio_lk_pnp PRIVATE
    Threads::Threads
    ${OpenCV_LIBS}
)

target_include_directories(fay_hand_tracker PRIVATE
    include
    "${FAYS_SDK_ROOT}/include"
)
target_link_libraries(fay_hand_tracker PRIVATE Threads::Threads ${OpenCV_LIBS})
if(FAY_ENABLE_RKNN)
    target_include_directories(fay_hand_tracker PRIVATE "${RKNN_INCLUDE_DIR}")
    target_link_libraries(fay_hand_tracker PRIVATE "${RKNN_RUNTIME_LIBRARY}")
    target_compile_definitions(fay_hand_tracker PRIVATE FAY_HAS_RKNN=1)
    target_sources(fay_hand_tracker PRIVATE src/rknn_model.cpp)
endif()

target_compile_options(fay_capture PRIVATE
    -Wall -Wextra -Wpedantic -Wconversion -Wshadow
)
target_compile_options(fay_preview PRIVATE
    -Wall -Wextra -Wpedantic -Wconversion -Wshadow
)
target_compile_options(fay_algorithm_supervisor PRIVATE
    -Wall -Wextra -Wpedantic -Wconversion -Wshadow
)
target_compile_options(fay_vio_lk_pnp PRIVATE
    -Wall -Wextra -Wpedantic -Wconversion -Wshadow
)
target_compile_options(fay_hand_tracker PRIVATE
    -Wall -Wextra -Wpedantic -Wconversion -Wshadow
)

set_target_properties(fay_capture PROPERTIES
    BUILD_RPATH "${FAYS_VIKIT_LIB_DIR};${FAYS_FT602_DIR}"
    INSTALL_RPATH "${FAYS_VIKIT_LIB_DIR};${FAYS_FT602_DIR}"
)

if(FAY_ENABLE_BASALT)
    find_package(Eigen3 REQUIRED)
    find_package(TBB REQUIRED)
    find_package(fmt REQUIRED)
    find_path(BASALT_INCLUDE_DIR basalt/vi_estimator/vio_estimator.h
        PATHS "${BASALT_ROOT}/include" NO_DEFAULT_PATH REQUIRED)
    find_path(BASALT_HEADERS_DIR basalt/calibration/calibration.hpp
        PATHS "${BASALT_ROOT}/thirdparty/basalt-headers/include" NO_DEFAULT_PATH REQUIRED)
    find_path(SOPHUS_INCLUDE_DIR sophus/se3.hpp
        PATHS
            "${BASALT_ROOT}/thirdparty/basalt-headers/thirdparty/Sophus"
            /usr/include
            /usr/local/include
        REQUIRED)
    find_library(BASALT_INTERNAL_LIBRARY NAMES basalt_internal
        PATHS "${BASALT_ROOT}/build" NO_DEFAULT_PATH REQUIRED)

    add_executable(fay_vio_basalt
        src/vio_basalt.cpp
        src/vio_input_shm.cpp
    )
    target_include_directories(fay_vio_basalt PRIVATE
        include
        "${FAYS_SDK_ROOT}/include"
        "${BASALT_INCLUDE_DIR}"
        "${BASALT_HEADERS_DIR}"
        "${SOPHUS_INCLUDE_DIR}"
        "${BASALT_ROOT}/thirdparty/vit"
        "${BASALT_ROOT}/build/include"
    )
    target_link_libraries(fay_vio_basalt PRIVATE
        Threads::Threads
        Eigen3::Eigen
        TBB::tbb
        "${BASALT_INTERNAL_LIBRARY}"
        fmt::fmt
        ${OpenCV_LIBS}
    )
    target_compile_options(fay_vio_basalt PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
    set_target_properties(fay_vio_basalt PROPERTIES
        BUILD_RPATH "${FAYS_VIKIT_LIB_DIR};${FAYS_FT602_DIR}"
        INSTALL_RPATH "${FAYS_VIKIT_LIB_DIR};${FAYS_FT602_DIR}"
    )
endif()
