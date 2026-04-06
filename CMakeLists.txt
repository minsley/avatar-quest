cmake_minimum_required(VERSION 3.10.2)
project(avatarquest C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# SDK paths
set(SDK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/deps/Meta-OpenXR-SDK/Samples)

# Build SDK dependencies and framework
add_subdirectory(${SDK_DIR}/3rdParty ${CMAKE_CURRENT_BINARY_DIR}/3rdParty)
add_subdirectory(${SDK_DIR}/SampleXrFramework ${CMAKE_CURRENT_BINARY_DIR}/SampleXrFramework)

# Our app
file(GLOB_RECURSE SRC_FILES src/*.cpp)

add_library(${PROJECT_NAME} MODULE ${SRC_FILES})

target_include_directories(${PROJECT_NAME} PRIVATE
    src
    ${ANDROID_NDK}/sources/android/native_app_glue
)

target_link_libraries(${PROJECT_NAME} PRIVATE
    samplexrframework
    android
    EGL
    GLESv3
    log
)

set_target_properties(${PROJECT_NAME} PROPERTIES LINK_FLAGS "-u ANativeActivity_onCreate")
