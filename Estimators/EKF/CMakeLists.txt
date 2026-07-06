# ============================================================================
# DropperEKF — Standalone PX4 EKF2 sandbox for the DropperOS project.
#
# This builds the PX4 EKF core library and its GTest suite WITHOUT any PX4
# platform, uORB, or NuttX dependency.  The EKF source is copied verbatim
# from PX4 (BSD-3-Clause); only build integration and stubs are new.
#
# Original code: Copyright (c) 2015-2023 PX4 Development Team.
# Modifications: DropperOS project — standalone CMake build.
# ============================================================================

cmake_minimum_required(VERSION 3.14)
project(DropperEKF LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)



# ── Feature flags (mirrors PX4 Kconfig) ─────────────────────────────────
# Turn ON everything present in the copied source.
# AUX_GLOBAL_POSITION is OFF because it needs real uORB pub/sub.
set(CONFIG_EKF2_AIRSPEED         ON)
set(CONFIG_EKF2_AUXVEL           ON)
set(CONFIG_EKF2_BAROMETER        ON)
set(CONFIG_EKF2_DRAG_FUSION      ON)
set(CONFIG_EKF2_EXTERNAL_VISION  ON)
set(CONFIG_EKF2_GNSS             ON)
set(CONFIG_EKF2_GNSS_YAW         ON)
set(CONFIG_EKF2_GRAVITY_FUSION   ON)
set(CONFIG_EKF2_MAGNETOMETER     ON)
set(CONFIG_EKF2_OPTICAL_FLOW     ON)
set(CONFIG_EKF2_RANGE_FINDER     ON)
set(CONFIG_EKF2_RANGING_BEACON   ON)
set(CONFIG_EKF2_SIDESLIP         ON)
set(CONFIG_EKF2_TERRAIN          ON)
set(CONFIG_EKF2_WIND             ON)
set(CONFIG_EKF2_BARO_COMPENSATION ON)
# Disabled — requires real uORB Subscription/Publication
set(CONFIG_EKF2_AUX_GLOBAL_POSITION OFF)

# Create compile definitions from the flags
foreach(flag
    CONFIG_EKF2_AIRSPEED CONFIG_EKF2_AUXVEL CONFIG_EKF2_BAROMETER
    CONFIG_EKF2_DRAG_FUSION CONFIG_EKF2_EXTERNAL_VISION CONFIG_EKF2_GNSS
    CONFIG_EKF2_GNSS_YAW CONFIG_EKF2_GRAVITY_FUSION CONFIG_EKF2_MAGNETOMETER
    CONFIG_EKF2_OPTICAL_FLOW CONFIG_EKF2_RANGE_FINDER CONFIG_EKF2_RANGING_BEACON
    CONFIG_EKF2_SIDESLIP CONFIG_EKF2_TERRAIN CONFIG_EKF2_WIND
    CONFIG_EKF2_BARO_COMPENSATION CONFIG_EKF2_AUX_GLOBAL_POSITION)
    if(${flag})
        add_definitions(-D${flag})
    endif()
endforeach()

# ── Compat symlink for PX4 test includes ─────────────────────────────────
# PX4 test files use two include styles that both need an "EKF/" alias:
#   • Absolute:  #include "EKF/ekf.h"
#   • Relative:  #include "../EKF/python/ekf_derivation/generated/..."
#
# The absolute style can be satisfied via an -I include path.
# The relative style (../EKF/...) is resolved relative to the source file's
# own directory and CANNOT be redirected through -I flags.  We therefore
# create the alias symlink in the SOURCE tree and record it in .gitignore.
#
# This symlink (EKF/EKF → EKFcore) is generated at cmake configure time.
# It is deliberately NOT committed to git.
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/EKF")
    file(CREATE_LINK ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore
         ${CMAKE_CURRENT_SOURCE_DIR}/EKF SYMBOLIC)
    message(STATUS "Created source-tree compat symlink: EKF → EKFcore")
endif()

# Also keep the build-dir copy for forward-compatibility with any future
# configuration that might remove the source-tree symlink.
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/compat_includes)
if(NOT EXISTS "${CMAKE_BINARY_DIR}/compat_includes/EKF")
    file(CREATE_LINK ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore
         ${CMAKE_BINARY_DIR}/compat_includes/EKF SYMBOLIC)
endif()

# ── Include paths ────────────────────────────────────────────────────────
# PX4 code uses several include styles:
#   <matrix/math.hpp>             →  needs lib/matrix/ on the path
#   <lib/matrix/matrix/math.hpp>  →  needs project root on the path
#   <mathlib/mathlib.h>           →  needs lib/ on the path
#   <lib/mathlib/mathlib.h>       →  needs project root on the path
#   <ekf_derivation/generated/*>  →  needs EKFcore/python/ on the path
#   <px4_platform_common/*.h>     →  needs stubs/ on the path
#   <uORB/topics/*.h>             →  needs stubs/ on the path
#   "EKF/ekf.h"                   →  needs compat_includes/ (PX4 tests)
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore
    ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore/aid_sources
    ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore/python
    ${CMAKE_CURRENT_SOURCE_DIR}/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/matrix
    ${CMAKE_CURRENT_SOURCE_DIR}/stubs
    ${CMAKE_BINARY_DIR}/compat_includes
)

# ── PX4 dependency libraries ────────────────────────────────────────────

# geo
add_library(geo STATIC lib/geo/geo.cpp)
target_include_directories(geo PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/matrix)

# lat_lon_alt
add_library(lat_lon_alt STATIC lib/lat_lon_alt/lat_lon_alt.cpp)
target_include_directories(lat_lon_alt PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/matrix)

# world_magnetic_model
add_library(world_magnetic_model STATIC lib/world_magnetic_model/geo_mag_declination.cpp)
target_include_directories(world_magnetic_model PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/lib)

# motion_planning (for test sensor_simulator trajectory mode)
add_library(motion_planning STATIC lib/motion_planning/VelocitySmoothing.cpp)
target_include_directories(motion_planning PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/matrix)

# bias_estimator (EKF internal sub-lib)
add_library(bias_estimator STATIC EKFcore/bias_estimator/bias_estimator.cpp)
target_include_directories(bias_estimator PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore
    ${CMAKE_CURRENT_SOURCE_DIR}/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/matrix)

# output_predictor (EKF internal sub-lib)
add_library(output_predictor STATIC EKFcore/output_predictor/output_predictor.cpp)
target_include_directories(output_predictor PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore
    ${CMAKE_CURRENT_SOURCE_DIR}/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/matrix)
target_link_libraries(output_predictor PUBLIC lat_lon_alt)

# yaw_estimator (EKF internal sub-lib, GNSS-dependent)
if(CONFIG_EKF2_GNSS)
    add_library(yaw_estimator STATIC EKFcore/yaw_estimator/EKFGSF_yaw.cpp)
    target_include_directories(yaw_estimator PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore
        ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore/yaw_estimator
        ${CMAKE_CURRENT_SOURCE_DIR}/lib
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/matrix)
endif()

# ── ecl_EKF — the main EKF library ──────────────────────────────────────

set(EKF_SRCS
    EKFcore/control.cpp
    EKFcore/covariance.cpp
    EKFcore/ekf.cpp
    EKFcore/ekf_helper.cpp
    EKFcore/estimator_interface.cpp
    EKFcore/height_control.cpp
    EKFcore/velocity_fusion.cpp
    EKFcore/position_fusion.cpp
    EKFcore/yaw_fusion.cpp
    EKFcore/imu_down_sampler/imu_down_sampler.cpp
    EKFcore/aid_sources/fake_height_control.cpp
    EKFcore/aid_sources/fake_pos_control.cpp
    EKFcore/aid_sources/ZeroGyroUpdate.cpp
    EKFcore/aid_sources/ZeroVelocityUpdate.cpp
)

if(CONFIG_EKF2_AIRSPEED)
    list(APPEND EKF_SRCS EKFcore/aid_sources/airspeed/airspeed_fusion.cpp)
endif()
if(CONFIG_EKF2_AUXVEL)
    list(APPEND EKF_SRCS EKFcore/aid_sources/auxvel/auxvel_fusion.cpp)
endif()
if(CONFIG_EKF2_BAROMETER)
    list(APPEND EKF_SRCS EKFcore/aid_sources/barometer/baro_height_control.cpp)
endif()
if(CONFIG_EKF2_DRAG_FUSION)
    list(APPEND EKF_SRCS EKFcore/aid_sources/drag/drag_fusion.cpp)
endif()
if(CONFIG_EKF2_EXTERNAL_VISION)
    list(APPEND EKF_SRCS
        EKFcore/aid_sources/external_vision/ev_control.cpp
        EKFcore/aid_sources/external_vision/ev_height_control.cpp
        EKFcore/aid_sources/external_vision/ev_pos_control.cpp
        EKFcore/aid_sources/external_vision/ev_vel_control.cpp
        EKFcore/aid_sources/external_vision/ev_yaw_control.cpp)
endif()
if(CONFIG_EKF2_GNSS)
    list(APPEND EKF_SRCS
        EKFcore/aid_sources/gnss/gnss_checks.cpp
        EKFcore/aid_sources/gnss/gnss_height_control.cpp
        EKFcore/aid_sources/gnss/gps_control.cpp)
    if(CONFIG_EKF2_GNSS_YAW)
        list(APPEND EKF_SRCS EKFcore/aid_sources/gnss/gnss_yaw_control.cpp)
    endif()
endif()
if(CONFIG_EKF2_GRAVITY_FUSION)
    list(APPEND EKF_SRCS EKFcore/aid_sources/gravity/gravity_fusion.cpp)
endif()
if(CONFIG_EKF2_MAGNETOMETER)
    list(APPEND EKF_SRCS
        EKFcore/aid_sources/magnetometer/mag_control.cpp
        EKFcore/aid_sources/magnetometer/mag_fusion.cpp)
endif()
if(CONFIG_EKF2_OPTICAL_FLOW)
    list(APPEND EKF_SRCS
        EKFcore/aid_sources/optical_flow/optical_flow_control.cpp
        EKFcore/aid_sources/optical_flow/optical_flow_fusion.cpp)
endif()
if(CONFIG_EKF2_RANGE_FINDER)
    list(APPEND EKF_SRCS
        EKFcore/aid_sources/range_finder/range_finder_consistency_check.cpp
        EKFcore/aid_sources/range_finder/range_height_control.cpp
        EKFcore/aid_sources/range_finder/range_height_fusion.cpp
        EKFcore/aid_sources/range_finder/sensor_range_finder.cpp)
endif()
if(CONFIG_EKF2_RANGING_BEACON)
    list(APPEND EKF_SRCS EKFcore/aid_sources/ranging_beacon/ranging_beacon_control.cpp)
endif()
if(CONFIG_EKF2_SIDESLIP)
    list(APPEND EKF_SRCS EKFcore/aid_sources/sideslip/sideslip_fusion.cpp)
endif()
if(CONFIG_EKF2_TERRAIN)
    list(APPEND EKF_SRCS EKFcore/terrain_control.cpp)
endif()
if(CONFIG_EKF2_WIND)
    list(APPEND EKF_SRCS EKFcore/wind.cpp)
endif()

add_library(ecl_EKF STATIC ${EKF_SRCS})

target_include_directories(ecl_EKF PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore
    ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore/aid_sources
    ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore/python
    ${CMAKE_CURRENT_SOURCE_DIR}/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/matrix
    ${CMAKE_CURRENT_SOURCE_DIR}/stubs
)

set(EKF_LINK_LIBS bias_estimator geo lat_lon_alt output_predictor world_magnetic_model)
if(CONFIG_EKF2_GNSS)
    list(APPEND EKF_LINK_LIBS yaw_estimator)
endif()

target_link_libraries(ecl_EKF PRIVATE ${EKF_LINK_LIBS})
target_compile_options(ecl_EKF PRIVATE -fno-associative-math)

# ── Tests ────────────────────────────────────────────────────────────────

enable_testing()
include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_definitions(-DTEST_DATA_PATH="${CMAKE_CURRENT_SOURCE_DIR}/test")

# sensor_simulator library
add_library(ecl_sensor_sim STATIC
    test/sensor_simulator/sensor_simulator.cpp
    test/sensor_simulator/ekf_wrapper.cpp
    test/sensor_simulator/ekf_logger.cpp
    test/sensor_simulator/sensor.cpp
    test/sensor_simulator/imu.cpp
    test/sensor_simulator/mag.cpp
    test/sensor_simulator/baro.cpp
    test/sensor_simulator/gps.cpp
    test/sensor_simulator/flow.cpp
    test/sensor_simulator/range_finder.cpp
    test/sensor_simulator/vio.cpp
    test/sensor_simulator/airspeed.cpp
)
target_include_directories(ecl_sensor_sim PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/test
    ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore
    ${CMAKE_CURRENT_SOURCE_DIR}/compat
    ${CMAKE_CURRENT_SOURCE_DIR}/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/matrix
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/motion_planning
    ${CMAKE_CURRENT_SOURCE_DIR}/stubs
)
target_link_libraries(ecl_sensor_sim PUBLIC ecl_EKF motion_planning)

# test_helper library
add_library(ecl_test_helper STATIC
    test/test_helper/comparison_helper.cpp
    test/test_helper/reset_logging_checker.cpp
)
target_include_directories(ecl_test_helper PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/test
    ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore
    ${CMAKE_CURRENT_SOURCE_DIR}/compat
    ${CMAKE_CURRENT_SOURCE_DIR}/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/matrix
    ${CMAKE_CURRENT_SOURCE_DIR}/stubs
)
target_link_libraries(ecl_test_helper PUBLIC ecl_EKF)

# Helper function to add an EKF test
function(add_ekf_test test_name)
    set(options "")
    set(one_value_args SRC)
    set(multi_value_args LINKLIBS)
    cmake_parse_arguments(TEST "${options}" "${one_value_args}" "${multi_value_args}" ${ARGN})
    add_executable(${test_name} test/${TEST_SRC})
    target_link_libraries(${test_name} PRIVATE ${TEST_LINKLIBS} GTest::gtest_main)
    target_include_directories(${test_name} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/test
        ${CMAKE_CURRENT_SOURCE_DIR}/EKFcore
        ${CMAKE_CURRENT_SOURCE_DIR}/compat
        ${CMAKE_CURRENT_SOURCE_DIR}/lib
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/matrix
        ${CMAKE_CURRENT_SOURCE_DIR}/stubs
    )
    add_test(NAME ${test_name} COMMAND ${test_name})
endfunction()

# Register all EKF tests (mirrors PX4 test/CMakeLists.txt)
add_ekf_test(test_EKF_accelerometer    SRC test_EKF_accelerometer.cpp    LINKLIBS ecl_EKF ecl_sensor_sim)
add_ekf_test(test_EKF_airspeed         SRC test_EKF_airspeed.cpp         LINKLIBS ecl_EKF ecl_sensor_sim ecl_test_helper)
add_ekf_test(test_EKF_basics           SRC test_EKF_basics.cpp           LINKLIBS ecl_EKF ecl_sensor_sim)
add_ekf_test(test_EKF_externalVision   SRC test_EKF_externalVision.cpp   LINKLIBS ecl_EKF ecl_sensor_sim ecl_test_helper)
add_ekf_test(test_EKF_fake_pos         SRC test_EKF_fake_pos.cpp         LINKLIBS ecl_EKF ecl_sensor_sim ecl_test_helper)
add_ekf_test(test_EKF_flow             SRC test_EKF_flow.cpp             LINKLIBS ecl_EKF ecl_sensor_sim ecl_test_helper)
add_ekf_test(test_EKF_flow_generated   SRC test_EKF_flow_generated.cpp   LINKLIBS ecl_EKF ecl_sensor_sim ecl_test_helper)
add_ekf_test(test_EKF_gyroscope        SRC test_EKF_gyroscope.cpp        LINKLIBS ecl_EKF ecl_sensor_sim)
add_ekf_test(test_EKF_fusionLogic      SRC test_EKF_fusionLogic.cpp      LINKLIBS ecl_EKF ecl_sensor_sim ecl_test_helper)
add_ekf_test(test_EKF_gps              SRC test_EKF_gps.cpp              LINKLIBS ecl_EKF ecl_sensor_sim ecl_test_helper)
add_ekf_test(test_EKF_gnss_yaw         SRC test_EKF_gnss_yaw.cpp         LINKLIBS ecl_EKF ecl_sensor_sim)
add_ekf_test(test_EKF_gnss_yaw_gen     SRC test_EKF_gnss_yaw_generated.cpp LINKLIBS ecl_EKF ecl_test_helper)
add_ekf_test(test_EKF_height_fusion    SRC test_EKF_height_fusion.cpp    LINKLIBS ecl_EKF ecl_sensor_sim ecl_test_helper)
add_ekf_test(test_EKF_imuSampling      SRC test_EKF_imuSampling.cpp      LINKLIBS ecl_EKF ecl_sensor_sim)
add_ekf_test(test_EKF_initialization   SRC test_EKF_initialization.cpp   LINKLIBS ecl_EKF ecl_sensor_sim)
add_ekf_test(test_EKF_mag              SRC test_EKF_mag.cpp              LINKLIBS ecl_EKF ecl_sensor_sim)
add_ekf_test(test_EKF_mag_decl_gen     SRC test_EKF_mag_declination_generated.cpp LINKLIBS ecl_EKF ecl_test_helper)
add_ekf_test(test_EKF_measurementSamp  SRC test_EKF_measurementSampling.cpp LINKLIBS ecl_EKF ecl_sensor_sim)
add_ekf_test(test_EKF_terrain          SRC test_EKF_terrain.cpp          LINKLIBS ecl_EKF ecl_sensor_sim ecl_test_helper)
add_ekf_test(test_EKF_utils            SRC test_EKF_utils.cpp            LINKLIBS ecl_EKF ecl_sensor_sim)
add_ekf_test(test_EKF_withReplayData   SRC test_EKF_withReplayData.cpp   LINKLIBS ecl_EKF ecl_sensor_sim)
add_ekf_test(test_EKF_yaw_estimator    SRC test_EKF_yaw_estimator.cpp    LINKLIBS ecl_EKF ecl_sensor_sim ecl_test_helper)
add_ekf_test(test_EKF_yaw_fusion_gen   SRC test_EKF_yaw_fusion_generated.cpp LINKLIBS ecl_EKF ecl_test_helper)
add_ekf_test(test_SensorRangeFinder    SRC test_SensorRangeFinder.cpp    LINKLIBS ecl_EKF ecl_sensor_sim)
add_ekf_test(test_EKF_drag_fusion      SRC test_EKF_drag_fusion.cpp      LINKLIBS ecl_EKF ecl_sensor_sim)
add_ekf_test(test_EKF_grounded         SRC test_EKF_grounded.cpp         LINKLIBS ecl_EKF ecl_sensor_sim)
