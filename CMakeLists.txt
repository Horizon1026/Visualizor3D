cmake_minimum_required( VERSION 3.10 )

project( visualizor_3d )

set( CMAKE_BUILD_TYPE "Release" )
set( CMAKE_CXX_FLAGS "-O3 -Wall -pthread" )
set( CMAKE_EXPORT_COMPILE_COMMANDS ON )
set( CMAKE_CXX_STANDARD 20 )
set( CMAKE_CXX_STANDARD_REQUIRED ON )
set( CMAKE_CXX_EXTENSIONS OFF )

# Add 3d visualizor.
if( NOT TARGET lib_3d_visualizor )
    add_subdirectory( src ${PROJECT_SOURCE_DIR}/build/lib_3d_visualizor )
endif()

# Create executable target to test visualizor basic.
add_executable( test_visualizor_basic
    test/test_visualizor_basic.cpp
)
target_link_libraries( test_visualizor_basic
    lib_3d_visualizor
)

# Create executable target to test visualizor gpu pipeline.
add_executable( test_visualizor_basic_gpu
    test/test_visualizor_basic_gpu.cpp
)
target_link_libraries( test_visualizor_basic_gpu
    lib_3d_visualizor
)

# Create executable target to test visualizor advanced.
add_executable( test_visualizor_advanced
    test/test_visualizor_advanced.cpp
)
target_link_libraries( test_visualizor_advanced
    lib_3d_visualizor
)
