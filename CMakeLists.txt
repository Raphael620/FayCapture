cmake_minimum_required(VERSION 3.16)
project(FayCapture VERSION 0.3.0 LANGUAGES CXX)

include(GNUInstallDirs)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_BUILD_RPATH_USE_ORIGIN ON)
set(CMAKE_INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}/faycapture")
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH FALSE)

find_package(Threads REQUIRED)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs features2d calib3d video dnn)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    set(FAYS_ARCH aarch64)
    set(FAY_PLATFORM_NAME rk3588-aarch64)
    set(FAY_DEB_ARCH arm64)
    set(FAY_RKNN_DEFAULT ON)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
    set(FAYS_ARCH x86_64)
    set(FAY_PLATFORM_NAME x86_64)
    set(FAY_DEB_ARCH amd64)
    set(FAY_RKNN_DEFAULT OFF)
else()
    message(FATAL_ERROR "Unsupported processor: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

set(FAYS_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/fayssdk"
    CACHE PATH "Minimal FaysSense VIKit SDK runtime root")
set(BASALT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/basalt"
    CACHE PATH "Bundled trimmed Basalt source root")
set(RKNN_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/rknn"
    CACHE PATH "Bundled RKNN runtime root")
option(FAY_ENABLE_BASALT "Build the Basalt VIO adapter" ON)
option(FAY_ENABLE_RKNN "Build the RKNN hand backend" ${FAY_RKNN_DEFAULT})
option(FAY_USE_PREBUILT_BASALT "Use the bundled architecture-specific Basalt library" ${FAY_RKNN_DEFAULT})
option(FAY_ENABLE_GPIOD "Build the libgpiod hardware button/LED controller" ${FAY_RKNN_DEFAULT})

# Support both the minimal in-tree SDK layout and the original vendor release.
if(EXISTS "${FAYS_SDK_ROOT}/lib/${FAYS_ARCH}/libfays_vikit.so")
    set(FAYS_VIKIT_LIB_DIR "${FAYS_SDK_ROOT}/lib/${FAYS_ARCH}")
    set(FAYS_FT602_DIR "${FAYS_VIKIT_LIB_DIR}")
else()
    set(FAYS_VIKIT_LIB_DIR "${FAYS_SDK_ROOT}/lib/fays_atrak/${FAYS_ARCH}/Release")
    set(FAYS_FT602_DIR "${FAYS_SDK_ROOT}/thirdparty/ft602-linux-${FAYS_ARCH}")
endif()

find_library(FAYS_VIKIT_LIBRARY NAMES fays_vikit
    PATHS "${FAYS_VIKIT_LIB_DIR}" NO_DEFAULT_PATH REQUIRED)
find_library(FAYS_FT602_LIBRARY NAMES ft602
    PATHS "${FAYS_FT602_DIR}" NO_DEFAULT_PATH REQUIRED)

if(FAY_ENABLE_RKNN)
    find_path(RKNN_INCLUDE_DIR rknn_api.h
        PATHS "${RKNN_ROOT}/include" /usr/include /usr/local/include REQUIRED)
    find_library(RKNN_RUNTIME_LIBRARY NAMES rknnrt
        PATHS "${RKNN_ROOT}/lib/${FAYS_ARCH}" /usr/lib /usr/local/lib REQUIRED)
endif()

set(FAY_COMMON_WARNINGS -Wall -Wextra -Wpedantic -Wconversion -Wshadow)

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
target_include_directories(fay_capture PRIVATE include "${FAYS_SDK_ROOT}/include")
target_link_libraries(fay_capture PRIVATE Threads::Threads
    "${FAYS_VIKIT_LIBRARY}"
    "-Wl,--no-as-needed" "${FAYS_FT602_LIBRARY}" "-Wl,--as-needed"
    ${OpenCV_LIBS})
target_compile_options(fay_capture PRIVATE ${FAY_COMMON_WARNINGS})
set_target_properties(fay_capture PROPERTIES
    BUILD_RPATH "${FAYS_VIKIT_LIB_DIR};${FAYS_FT602_DIR}")

add_executable(fay_preview
    src/preview_server.cpp
    src/preview_shm.cpp
    src/vio_input_shm.cpp
    src/stereo_rectifier.cpp
)
target_include_directories(fay_preview PRIVATE include "${FAYS_SDK_ROOT}/include")
target_link_libraries(fay_preview PRIVATE Threads::Threads ${OpenCV_LIBS})
target_compile_options(fay_preview PRIVATE ${FAY_COMMON_WARNINGS})

add_executable(fay_algorithm_supervisor
    src/algorithm_supervisor.cpp
    src/control_server.cpp
)
target_include_directories(fay_algorithm_supervisor PRIVATE include)
target_link_libraries(fay_algorithm_supervisor PRIVATE Threads::Threads)
target_compile_options(fay_algorithm_supervisor PRIVATE ${FAY_COMMON_WARNINGS})

if(FAY_ENABLE_GPIOD)
    find_path(GPIOD_INCLUDE_DIR gpiod.h
        PATHS /usr/include /usr/local/include REQUIRED)
    find_library(GPIOD_LIBRARY NAMES gpiod
        PATHS /usr/lib /usr/local/lib REQUIRED)

    add_executable(fay_hardware_controller src/hardware_controller.cpp)
    target_include_directories(fay_hardware_controller PRIVATE "${GPIOD_INCLUDE_DIR}")
    target_link_libraries(fay_hardware_controller PRIVATE Threads::Threads "${GPIOD_LIBRARY}")
    target_compile_options(fay_hardware_controller PRIVATE ${FAY_COMMON_WARNINGS})
endif()

add_executable(fay_preview_publish_image
    tools/preview_publish_image.cpp
    src/preview_shm.cpp
)
target_include_directories(fay_preview_publish_image PRIVATE include "${FAYS_SDK_ROOT}/include")
target_link_libraries(fay_preview_publish_image PRIVATE ${OpenCV_LIBS})
target_compile_options(fay_preview_publish_image PRIVATE ${FAY_COMMON_WARNINGS})

add_executable(fay_vio_lk_pnp
    src/vio_lk_pnp.cpp
    src/vio_input_shm.cpp
)
target_include_directories(fay_vio_lk_pnp PRIVATE include "${FAYS_SDK_ROOT}/include")
target_link_libraries(fay_vio_lk_pnp PRIVATE Threads::Threads ${OpenCV_LIBS})
target_compile_options(fay_vio_lk_pnp PRIVATE ${FAY_COMMON_WARNINGS})

add_executable(fay_hand_tracker
    src/hand_tracker.cpp
    src/hand_model.cpp
    src/preview_shm.cpp
    src/stereo_rectifier.cpp
)
target_include_directories(fay_hand_tracker PRIVATE include "${FAYS_SDK_ROOT}/include")
target_link_libraries(fay_hand_tracker PRIVATE Threads::Threads ${OpenCV_LIBS})
target_compile_options(fay_hand_tracker PRIVATE ${FAY_COMMON_WARNINGS})

if(FAY_ENABLE_RKNN)
    add_executable(fay_rknn_inspect src/rknn_inspect.cpp)
    target_include_directories(fay_rknn_inspect PRIVATE "${RKNN_INCLUDE_DIR}")
    target_link_libraries(fay_rknn_inspect PRIVATE "${RKNN_RUNTIME_LIBRARY}")
    target_compile_options(fay_rknn_inspect PRIVATE ${FAY_COMMON_WARNINGS})
    set_target_properties(fay_rknn_inspect PROPERTIES
        BUILD_RPATH "${RKNN_ROOT}/lib/${FAYS_ARCH}")

    target_include_directories(fay_hand_tracker PRIVATE "${RKNN_INCLUDE_DIR}")
    target_link_libraries(fay_hand_tracker PRIVATE "${RKNN_RUNTIME_LIBRARY}")
    target_compile_definitions(fay_hand_tracker PRIVATE FAY_HAS_RKNN=1)
    target_sources(fay_hand_tracker PRIVATE src/rknn_model.cpp)
    set_property(TARGET fay_hand_tracker APPEND PROPERTY
        BUILD_RPATH "${RKNN_ROOT}/lib/${FAYS_ARCH}")
endif()

if(FAY_ENABLE_BASALT)
    find_package(Eigen3 REQUIRED)
    find_package(TBB REQUIRED)
    find_package(fmt REQUIRED)
    find_path(BASALT_INCLUDE_DIR basalt/vi_estimator/vio_estimator.h
        PATHS "${BASALT_ROOT}/include" NO_DEFAULT_PATH REQUIRED)
    find_path(BASALT_HEADERS_DIR basalt/calibration/calibration.hpp
        PATHS "${BASALT_ROOT}/thirdparty/basalt-headers/include" NO_DEFAULT_PATH REQUIRED)
    find_path(SOPHUS_INCLUDE_DIR sophus/se3.hpp
        PATHS "${BASALT_ROOT}/thirdparty/basalt-headers/thirdparty/Sophus"
              /usr/include /usr/local/include REQUIRED)

    if(FAY_USE_PREBUILT_BASALT)
        set(BASALT_LIBRARY_HINT "${BASALT_ROOT}/artifacts/lib")
        set(BASALT_GENERATED_INCLUDE_DIR "${BASALT_ROOT}/artifacts/include")
    else()
        set(BASALT_LIBRARY_HINT "${BASALT_ROOT}/build")
        set(BASALT_GENERATED_INCLUDE_DIR "${BASALT_ROOT}/build/include")
    endif()
    find_library(BASALT_INTERNAL_LIBRARY NAMES basalt_internal
        PATHS "${BASALT_LIBRARY_HINT}" NO_DEFAULT_PATH REQUIRED)

    add_executable(fay_vio_basalt src/vio_basalt.cpp src/vio_input_shm.cpp)
    target_include_directories(fay_vio_basalt PRIVATE
        include
        "${FAYS_SDK_ROOT}/include"
        "${BASALT_INCLUDE_DIR}"
        "${BASALT_HEADERS_DIR}"
        "${SOPHUS_INCLUDE_DIR}"
        "${BASALT_ROOT}/thirdparty/vit"
        "${BASALT_GENERATED_INCLUDE_DIR}"
    )
    target_link_libraries(fay_vio_basalt PRIVATE
        Threads::Threads Eigen3::Eigen TBB::tbb
        "${BASALT_INTERNAL_LIBRARY}" fmt::fmt ${OpenCV_LIBS})
    target_compile_options(fay_vio_basalt PRIVATE ${FAY_COMMON_WARNINGS})
endif()

set(FAY_RUNTIME_TARGETS
    fay_capture fay_preview fay_algorithm_supervisor fay_preview_publish_image
    fay_vio_lk_pnp fay_hand_tracker)
if(TARGET fay_vio_basalt)
    list(APPEND FAY_RUNTIME_TARGETS fay_vio_basalt)
endif()
if(TARGET fay_rknn_inspect)
    list(APPEND FAY_RUNTIME_TARGETS fay_rknn_inspect)
endif()
if(TARGET fay_hardware_controller)
    list(APPEND FAY_RUNTIME_TARGETS fay_hardware_controller)
endif()
install(TARGETS ${FAY_RUNTIME_TARGETS} RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

install(FILES "${FAYS_VIKIT_LIBRARY}" "${FAYS_FT602_LIBRARY}"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/faycapture")
if(FAY_ENABLE_RKNN)
    install(FILES "${RKNN_RUNTIME_LIBRARY}" DESTINATION "${CMAKE_INSTALL_LIBDIR}/faycapture")
endif()
install(DIRECTORY config/ DESTINATION config
    PATTERN "*.bak*" EXCLUDE PATTERN "*orbslam3*" EXCLUDE)
install(DIRECTORY models/ DESTINATION models
    PATTERN "*.bak*" EXCLUDE PATTERN "__pycache__" EXCLUDE)
install(DIRECTORY scripts/ DESTINATION scripts USE_SOURCE_PERMISSIONS
    PATTERN "*.bak*" EXCLUDE)
install(DIRECTORY tools/ DESTINATION tools USE_SOURCE_PERMISSIONS
    PATTERN "*.bak*" EXCLUDE PATTERN "*.cpp" EXCLUDE
    PATTERN "*orbslam3*" EXCLUDE PATTERN "__pycache__" EXCLUDE)
file(GLOB FAY_SHELL_PROGRAMS "${CMAKE_CURRENT_SOURCE_DIR}/scripts/*.sh")
file(GLOB FAY_PYTHON_PROGRAMS "${CMAKE_CURRENT_SOURCE_DIR}/tools/*.py")
list(FILTER FAY_PYTHON_PROGRAMS EXCLUDE REGEX "patch_orbslam3")
install(PROGRAMS ${FAY_SHELL_PROGRAMS} DESTINATION scripts)
install(PROGRAMS ${FAY_PYTHON_PROGRAMS} DESTINATION tools)
install(DIRECTORY docs/ DESTINATION docs PATTERN "*.bak*" EXCLUDE)
install(DIRECTORY desktop/ DESTINATION desktop)
install(DIRECTORY "${FAYS_SDK_ROOT}/include/" DESTINATION include)
install(FILES "${FAYS_SDK_ROOT}/udev/51-ftd3xx.rules" DESTINATION share/faycapture/udev)
if(TARGET fay_hardware_controller)
    install(FILES packaging/99-faycapture-gpio.rules DESTINATION share/faycapture/udev)
endif()
install(FILES README.md DESTINATION .)

set(CPACK_PACKAGE_NAME faycapture)
set(CPACK_PACKAGE_VENDOR "FayCapture Project")
set(CPACK_PACKAGE_CONTACT "FayCapture Maintainers")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "Synchronized stereo/IMU capture with Basalt VIO and Hand tracking")
set(CPACK_PACKAGE_VERSION ${PROJECT_VERSION})
set(CPACK_PACKAGE_FILE_NAME "faycapture-${PROJECT_VERSION}-${FAY_PLATFORM_NAME}")
set(CPACK_PACKAGING_INSTALL_PREFIX "/opt/faycapture")
set(CPACK_INCLUDE_TOPLEVEL_DIRECTORY OFF)
set(CPACK_GENERATOR "TGZ;DEB")
set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE "${FAY_DEB_ARCH}")
set(CPACK_DEBIAN_FILE_NAME DEB-DEFAULT)
set(CPACK_DEBIAN_PACKAGE_DEPENDS
    "libopencv-dev, libtbb-dev, libfmt-dev, ffmpeg, python3, v4l-utils")
if(FAYS_ARCH STREQUAL "aarch64")
    string(APPEND CPACK_DEBIAN_PACKAGE_DEPENDS
        ", gstreamer1.0-tools, libgpiod2 | libgpiod2t64")
endif()
set(CPACK_DEBIAN_PACKAGE_CONTROL_EXTRA
    "${CMAKE_CURRENT_SOURCE_DIR}/packaging/postinst;${CMAKE_CURRENT_SOURCE_DIR}/packaging/prerm")
include(CPack)
