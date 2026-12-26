aux_source_directory( . AUX_SRC_3D_VISUALIZOR )

# Add some components of slam utility.
set( SLAM_UTILITY_PATH ${PROJECT_SOURCE_DIR}/../Slam_Utility )
if( NOT TARGET lib_slam_utility_basic_type )
    add_subdirectory( ${SLAM_UTILITY_PATH}/src/basic_type ${PROJECT_SOURCE_DIR}/build/lib_slam_utility_basic_type )
endif()
if( NOT TARGET lib_slam_utility_log )
    add_subdirectory( ${SLAM_UTILITY_PATH}/src/log ${PROJECT_SOURCE_DIR}/build/lib_slam_utility_log )
endif()
if( NOT TARGET lib_slam_utility_memory )
    add_subdirectory( ${SLAM_UTILITY_PATH}/src/memory ${PROJECT_SOURCE_DIR}/build/lib_slam_utility_memory )
endif()
if( NOT TARGET lib_slam_utility_math )
    add_subdirectory( ${SLAM_UTILITY_PATH}/src/math ${PROJECT_SOURCE_DIR}/build/lib_slam_utility_math )
endif()
if( NOT TARGET lib_slam_utility_operate )
    add_subdirectory( ${SLAM_UTILITY_PATH}/src/operate ${PROJECT_SOURCE_DIR}/build/lib_slam_utility_operate )
endif()

# Add all relative components of slam utility data type.
if( NOT TARGET lib_image )
    add_subdirectory( ${SLAM_UTILITY_PATH}/src/data_type/image ${PROJECT_SOURCE_DIR}/build/lib_image )
endif()
if( NOT TARGET lib_3d_gaussian )
    add_subdirectory( ${SLAM_UTILITY_PATH}/src/data_type/3d_gaussian ${PROJECT_SOURCE_DIR}/build/lib_3d_gaussian )
endif()

# Add image painter.
set( IMAGE_PAINTER_PATH ${PROJECT_SOURCE_DIR}/../Image_Painter )
if( NOT TARGET lib_image_painter )
    add_subdirectory( ${IMAGE_PAINTER_PATH}/src ${PROJECT_SOURCE_DIR}/build/lib_image_painter )
endif()

# Add dependence for visualizor.
if( NOT TARGET lib_glad_khr )
    add_subdirectory( ${SLAM_UTILITY_PATH}/3rd_libraries/glad+khr ${CMAKE_CURRENT_BINARY_DIR}/lib_glad_khr )
endif()

add_library( lib_3d_visualizor ${AUX_SRC_3D_VISUALIZOR} )
target_include_directories( lib_3d_visualizor PUBLIC
    .
)
target_link_libraries( lib_3d_visualizor
    lib_slam_utility_basic_type
    lib_slam_utility_log
    lib_slam_utility_memory
    lib_slam_utility_math
    lib_slam_utility_operate

    lib_image
    lib_3d_gaussian
    lib_image_painter
    lib_glad_khr
)
