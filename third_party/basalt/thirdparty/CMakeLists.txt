cmake_minimum_required(VERSION 3.10...3.18)

add_library(nlohmann::json INTERFACE IMPORTED GLOBAL)
set_property(TARGET nlohmann::json PROPERTY INTERFACE_INCLUDE_DIRECTORIES ${CMAKE_CURRENT_SOURCE_DIR}/json/)

add_subdirectory(basalt-headers EXCLUDE_FROM_ALL)
#add_subdirectory(ros EXCLUDE_FROM_ALL)
#add_subdirectory(apriltag EXCLUDE_FROM_ALL)

# Create library target for CLI11
add_library(basalt_cli11 INTERFACE)
target_include_directories(basalt_cli11 INTERFACE CLI11/include)
target_link_libraries(basalt_cli11 INTERFACE basalt::cli11)
target_compile_definitions(basalt_cli11 INTERFACE CLI11_IS_SYSTEM_HEADER)

# Create library target for magic_enum
add_library(basalt_magic_enum INTERFACE)
target_include_directories(basalt_magic_enum INTERFACE magic_enum/include)
target_link_libraries(basalt_magic_enum INTERFACE basalt::magic_enum)

# see: https://github.com/stevenlovegrove/Pangolin/issues/737
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

if(NOT BASALT_BUILD_SHARED_LIBRARY_ONLY)
# Hack to disable march=native in opengv
set(opengv_set_march_default OFF)

add_subdirectory(opengv EXCLUDE_FROM_ALL)

# Hack to disable CPack in Pangolin.
if(POLICY CMP0077)
  cmake_policy(SET CMP0077 NEW)
endif()

add_subdirectory(Pangolin EXCLUDE_FROM_ALL)
endif()

# fix opengv: c++17 and debug postfix
if(NOT BASALT_BUILD_SHARED_LIBRARY_ONLY)
set_target_properties(opengv PROPERTIES
  CXX_STANDARD 14
  DEBUG_POSTFIX ""
)
# fix opengv: compile options (CMAKE_CXX_FLAGS is overwritten by Opengv)
target_compile_options(opengv PRIVATE
  "$<$<NOT:$<BOOL:${MSVC}>>:-Wno-deprecated-copy;-Wno-implicit-fallthrough>"
)
endif()

# TODO: enable once mpark issue is fixed upstream pangolin
#set_target_properties(pangolin PROPERTIES
#  CXX_STANDARD 17)

if(NOT BASALT_BUILD_SHARED_LIBRARY_ONLY)
# fix pangolin: gcc
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_compile_options(pangolin PRIVATE "-Wno-implicit-fallthrough")
endif()
# fix pangolin: macOS
if(APPLE)
  target_compile_options(pangolin PRIVATE "-Wno-objc-missing-super-calls")
endif()
# fix pangolin: macOS >= 10.14 Mojave
if(APPLE AND CMAKE_SYSTEM_VERSION VERSION_GREATER_EQUAL 18.0.0)
  target_compile_options(pangolin PRIVATE "-Wno-deprecated-declarations")
  if((CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang" OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang") AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 13.0.0)
    target_compile_options(pangolin PRIVATE "-Wno-deprecated-copy")
  endif()
endif()
# fix pangolin: clang
if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang" OR CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang")
  target_compile_options(pangolin PRIVATE "-Wno-null-pointer-arithmetic")
endif()
# fix pangolin: clang >= 8.0
if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 8.0.0)
  target_compile_options(pangolin PRIVATE "-Wno-defaulted-function-deleted")
endif()
# fix pangolin: clang >= 10.0
if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 10.0.0)
  target_compile_options(pangolin PRIVATE "-Wno-deprecated-copy")
endif()
# fix pangolin: clang >= 13.0
if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 13.0.0)
  target_compile_options(pangolin PRIVATE "-Wno-unused-but-set-variable;-Wno-null-pointer-subtraction")
endif()
# fix pangolin: clang >= 14.0
if((CMAKE_CXX_COMPILER_ID STREQUAL "Clang" OR CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang") AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 14.0.0)
  target_compile_options(pangolin PRIVATE "-Wno-unused-but-set-variable")
endif()
# fix pangolin: GCC >= 9.0
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 9.0)
  target_compile_options(pangolin PRIVATE "-Wno-stringop-truncation;-Wno-deprecated-copy")
endif()
# fix pangolin: GCC >= 10.0
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 10.0)
  target_compile_options(pangolin PRIVATE "-Wno-parentheses")
endif()
endif()

# check here the directories for the pangolin and opengv targets, and
# display the found directories during cmake configuration
if(NOT BASALT_BUILD_SHARED_LIBRARY_ONLY)
foreach(_target opengv pangolin)
  if(TARGET ${_target})
    get_target_property(_source_dir ${_target} SOURCE_DIR)
    message(STATUS "Found ${_target}: ${_source_dir}")
  else()
    message(WARNING "Target ${_target} not found! (expected to find the downloaded subproject)")
  endif()
endforeach()

# opengv and pangolin assume that eigen is found outside the source
# tree, so we need to ensure that when the target were imported
# before, the include directories are properly set
foreach(_target opengv pangolin)
  if(TARGET ${_target})
    set_target_properties(${_target} PROPERTIES
      INTERFACE_INCLUDE_DIRECTORIES "${EIGEN3_INCLUDE_DIR}"
    )
  endif()
endforeach()
endif()

# check that thirdparty eigen is not visible when using system eigen
if (EIGEN3_INCLUDE_DIR MATCHES "^${CMAKE_SOURCE_DIR}.*")
  message(FATAL_ERROR "EIGEN3_INCLUDE_DIR contains a path from the source tree. "
    "System Eigen was not found, or a version of Eigen in the Basalt source tree is being used "
    "instead. This is likely a misconfiguration. If using system Eigen, delete "
    "'thirdparty/basalt-headers/thirdparty/eigen' to avoid potential issues.")
endif()

# ensure that the opengv and pangolin target directories are not set to
# a path that includes the basalt source tree's eigen
if(NOT BASALT_BUILD_SHARED_LIBRARY_ONLY)
  foreach(_target opengv pangolin)
    if(TARGET ${_target})
      get_target_property(_dirs ${_target} INTERFACE_INCLUDE_DIRECTORIES)
      if(_dirs)
        foreach(_dir IN LISTS _dirs)
          if(_dir MATCHES ".*/eigen(/unsupported)?$")
            message(FATAL_ERROR "Target ${_target} has Eigen include dir '${_dir}'"
              " that is inside the Basalt source tree. This is a misconfiguration."
              " Please ensure system Eigen is properly found and/or delete"
              " 'thirdparty/basalt-headers/thirdparty/eigen'.")
          endif()
        endforeach()
      endif()
    endif()
  endforeach()
endif()
