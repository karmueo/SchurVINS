cmake_minimum_required(VERSION 3.16)
project(schurvins_standalone LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Architecture-aware optimization flags (safe for aarch64 RK3576 and x86_64)
set(SVO_COMMON_FLAGS "-pthread -D_LINUX -D_REENTRANT -Wno-unused-variable -Wno-unused-but-set-variable -Wno-unknown-pragmas -Wno-unused-but-set-parameter -Wno-int-in-bool-context -Wno-maybe-uninitialized -Wno-unused-function -Wno-deprecated-declarations")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|ARM64")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${SVO_COMMON_FLAGS} -march=armv8-a+simd -D__ARM_NEON__ -DHAVE_FAST_NEON")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${SVO_COMMON_FLAGS} -march=native")
else()
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${SVO_COMMON_FLAGS}")
endif()

set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")

add_definitions(-DSVO_DEPTHFILTER_IN_REPROJECTOR)

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Boost REQUIRED COMPONENTS system filesystem thread)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

find_package(glog QUIET)
if(NOT glog_FOUND)
  find_library(GLOG_LIBRARY NAMES glog REQUIRED)
  find_path(GLOG_INCLUDE_DIR NAMES glog/logging.h REQUIRED)
  add_library(glog::glog UNKNOWN IMPORTED)
  set_target_properties(glog::glog PROPERTIES
    IMPORTED_LOCATION "${GLOG_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${GLOG_INCLUDE_DIR}")
endif()

find_package(gflags QUIET)
if(NOT gflags_FOUND)
  find_library(GFLAGS_LIBRARY NAMES gflags REQUIRED)
  find_path(GFLAGS_INCLUDE_DIR NAMES gflags/gflags.h REQUIRED)
  add_library(gflags UNKNOWN IMPORTED)
  set_target_properties(gflags PROPERTIES
    IMPORTED_LOCATION "${GFLAGS_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${GFLAGS_INCLUDE_DIR}")
endif()

# ------------------------------------------------------------------------------
# Thirdparty: fast_neon
# ------------------------------------------------------------------------------
set(FAST_NEON_DIR "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/fast_neon")
set(FAST_NEON_SOURCES
  "${FAST_NEON_DIR}/src/fast_9.cpp"
  "${FAST_NEON_DIR}/src/fast_10.cpp"
  "${FAST_NEON_DIR}/src/fast_10_score.cpp"
  "${FAST_NEON_DIR}/src/nonmax_3x3.cpp"
)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|ARM64")
  list(APPEND FAST_NEON_SOURCES "${FAST_NEON_DIR}/src/faster_corner_9_neon.cpp")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
  list(APPEND FAST_NEON_SOURCES "${FAST_NEON_DIR}/src/faster_corner_10_sse.cpp")
endif()

add_library(fast_neon STATIC ${FAST_NEON_SOURCES})
target_include_directories(fast_neon PUBLIC "${FAST_NEON_DIR}/include")
target_compile_options(fast_neon PRIVATE -Wno-register)

# ------------------------------------------------------------------------------
# Core libraries
# ------------------------------------------------------------------------------
set(MINKINDR_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/minkindr/minkindr/include")

add_library(rpg_common STATIC
  rpg_common/src/fs.cpp
)
target_include_directories(rpg_common PUBLIC
  rpg_common/include
  ${EIGEN3_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(rpg_common PUBLIC glog::glog ${OpenCV_LIBS})

add_library(vikit_common STATIC
  vikit/vikit_common/src/homography.cpp
  vikit/vikit_common/src/math_utils.cpp
  vikit/vikit_common/src/performance_monitor.cpp
  vikit/vikit_common/src/sample.cpp
  vikit/vikit_common/src/user_input_thread.cpp
  vikit/vikit_common/src/vision.cpp
)
target_include_directories(vikit_common PUBLIC
  vikit/vikit_common/include
  ${MINKINDR_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(vikit_common PUBLIC
  rpg_common
  ${OpenCV_LIBS}
  yaml-cpp
  glog::glog
)

add_library(vikit_cameras STATIC
  vikit/vikit_cameras/src/camera_factory.cpp
  vikit/vikit_cameras/src/ncamera.cpp
  vikit/vikit_cameras/src/camera_geometry_base.cpp
  vikit/vikit_cameras/src/camera_yaml_serialization.cpp
  vikit/vikit_cameras/src/equidistant_fisheye_geometry.cpp
  vikit/vikit_cameras/src/equidistant_fisheye_projection.cpp
  vikit/vikit_cameras/src/omni_geometry.cpp
  vikit/vikit_cameras/src/omni_projection.cpp
  vikit/vikit_cameras/src/ncamera_yaml_serialization.cpp
)
target_include_directories(vikit_cameras PUBLIC
  vikit/vikit_cameras/include
)
target_link_libraries(vikit_cameras PUBLIC
  vikit_common
  yaml-cpp
  ${OpenCV_LIBS}
)

add_library(vikit_solver STATIC
  vikit/vikit_solver/src/robust_cost.cpp
)
target_include_directories(vikit_solver PUBLIC
  vikit/vikit_solver/include
)
target_link_libraries(vikit_solver PUBLIC
  vikit_common
)

add_library(svo_common STATIC
  svo_common/src/frame.cpp
  svo_common/src/point.cpp
  svo_common/src/local_feature.cpp
)
target_include_directories(svo_common PUBLIC
  svo_common/include
)
target_link_libraries(svo_common PUBLIC
  vikit_cameras
  vikit_common
  rpg_common
  fast_neon
  ${OpenCV_LIBS}
)

add_library(svo_vio_common STATIC
  svo_vio_common/src/vio_common.cpp
  svo_vio_common/src/test_utils.cpp
)
target_include_directories(svo_vio_common PUBLIC
  svo_vio_common/include
)
target_link_libraries(svo_vio_common PUBLIC
  svo_common
)

add_library(svo_direct STATIC
  svo_direct/src/patch_warp.cpp
  svo_direct/src/feature_alignment.cpp
  svo_direct/src/feature_detection.cpp
  svo_direct/src/feature_detection_utils.cpp
  svo_direct/src/matcher.cpp
  svo_direct/src/depth_filter.cpp
  svo_direct/src/depth_estimation.cpp
  svo_direct/src/elder_zucker.cpp
)
target_include_directories(svo_direct PUBLIC
  svo_direct/include
)
target_link_libraries(svo_direct PUBLIC
  svo_common
  vikit_solver
  fast_neon
  ${OpenCV_LIBS}
  Boost::thread
)

add_library(svo_img_align STATIC
  svo_img_align/src/sparse_img_align_base.cpp
  svo_img_align/src/sparse_img_align.cpp
)
target_include_directories(svo_img_align PUBLIC
  svo_img_align/include
)
target_link_libraries(svo_img_align PUBLIC
  svo_common
  svo_direct
)

add_library(svo_tracker STATIC
  svo_tracker/src/feature_tracking_types.cpp
  svo_tracker/src/feature_tracking_utils.cpp
  svo_tracker/src/feature_tracking_viz.cpp
  svo_tracker/src/feature_tracker.cpp
)
target_include_directories(svo_tracker PUBLIC
  svo_tracker/include
)
target_link_libraries(svo_tracker PUBLIC
  svo_common
  svo_direct
)

add_library(svo STATIC
  svo/src/frame_handler_mono.cpp
  svo/src/frame_handler_stereo.cpp
  svo/src/frame_handler_array.cpp
  svo/src/frame_handler_base.cpp
  svo/src/map.cpp
  svo/src/pose_optimizer.cpp
  svo/src/schur_vins.cpp
  svo/src/initialization.cpp
  svo/src/reprojector.cpp
  svo/src/imu_handler.cpp
  svo/src/stereo_triangulation.cpp
  svo/src/io.cpp
)
target_include_directories(svo PUBLIC
  svo/include
)
target_link_libraries(svo PUBLIC
  svo_common
  svo_vio_common
  svo_direct
  svo_img_align
  svo_tracker
  yaml-cpp
  Boost::system
  Boost::filesystem
  Boost::thread
  Threads::Threads
)

# ------------------------------------------------------------------------------
# Offline RAW VIO executables
# ------------------------------------------------------------------------------
add_library(schurvins_raw_replay STATIC
  schurvins_app/src/raw_replay.cpp
  schurvins_app/src/raw_dataset.cpp
  schurvins_app/src/calibration_loader.cpp
  schurvins_app/src/config_loader.cpp
  schurvins_app/src/trajectory_writer.cpp
)
target_include_directories(schurvins_raw_replay PUBLIC
  schurvins_app/include
)
target_link_libraries(schurvins_raw_replay
  PUBLIC Eigen3::Eigen
  PRIVATE
    svo
    yaml-cpp
    glog::glog
    gflags
    ${OpenCV_LIBS}
    Threads::Threads
)

add_executable(schurvins_raw_runner schurvins_app/src/main.cpp)
target_link_libraries(schurvins_raw_runner PRIVATE schurvins_raw_replay)

add_executable(schurvins_raw_batch_runner schurvins_app/src/batch_main.cpp)
target_link_libraries(schurvins_raw_batch_runner PRIVATE schurvins_raw_replay)
