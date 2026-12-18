cmake_minimum_required(VERSION 3.16)
project(ffw_collision_checker)

# Optimised by default (colcon passes no build type): the IK solver (Eigen / proxsuite) is ~10x slower at -O0,
# which the auto-unstick planner (thousands of solves per plan) cannot afford. Override with -DCMAKE_BUILD_TYPE=.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ---------------------------------------------------------------------------
# Run MuJoCo installer / Update Checker
# ---------------------------------------------------------------------------
set(MUJOCO_DIR ${CMAKE_CURRENT_SOURCE_DIR}/3rd_party/mujoco)
set(STAMP_FILE ${MUJOCO_DIR}/.installed)

message(STATUS "[MuJoCo] Checking for updates...")

# We execute the script every time. The script itself handles the logic 
# of whether to download (if new version exists) or skip (if up to date).
execute_process(
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/3rd_party/install_mujoco.sh
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/3rd_party
    RESULT_VARIABLE MUJOCO_INSTALL_STATUS
)

if(NOT MUJOCO_INSTALL_STATUS EQUAL 0)
    message(FATAL_ERROR "[MuJoCo] Installation or update failed.")
endif()

# Read the version string produced by the script for the install(FILES) step
if(EXISTS ${STAMP_FILE})
    file(READ ${STAMP_FILE} MUJOCO_VERSION_STR)
    string(STRIP "${MUJOCO_VERSION_STR}" MUJOCO_VERSION_STR)
else()
    set(MUJOCO_VERSION_STR "3.0.0") # Generic fallback
endif()

# ---------------------------------------------------------------------------
# Run proxsuite installer / Update Checker
# ---------------------------------------------------------------------------
set(PROXSUITE_SRC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/3rd_party/proxsuite)
set(PROXSUITE_INSTALL_DIR ${PROXSUITE_SRC_DIR}/install)
set(PROXSUITE_STAMP_FILE ${PROXSUITE_SRC_DIR}/.installed)

message(STATUS "[proxsuite] Checking for updates...")

# Must run at configure time because find_package(proxsuite) is also configure-time.
execute_process(
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/3rd_party/install_proxsuite.sh
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/3rd_party
    RESULT_VARIABLE PROXSUITE_INSTALL_STATUS
)

if(NOT PROXSUITE_INSTALL_STATUS EQUAL 0)
    message(FATAL_ERROR "[proxsuite] Installation or update failed.")
endif()

if(EXISTS ${PROXSUITE_STAMP_FILE})
    file(READ ${PROXSUITE_STAMP_FILE} PROXSUITE_HASH_STR)
    string(STRIP "${PROXSUITE_HASH_STR}" PROXSUITE_HASH_STR)
else()
    set(PROXSUITE_HASH_STR "unknown")
endif()

# ---------------------------------------------------------------------------
# Add MuJoCo paths
# ---------------------------------------------------------------------------
set(MUJOCO_INCLUDE_DIR ${MUJOCO_DIR}/include)
set(MUJOCO_LIBRARY ${MUJOCO_DIR}/lib/libmujoco.so)
set(PROXSUITE_INCLUDE_DIR ${PROXSUITE_INSTALL_DIR}/include)
set(PROXSUITE_LIBRARY_DIR ${PROXSUITE_INSTALL_DIR}/lib)

message(STATUS "[MuJoCo] Include: ${MUJOCO_INCLUDE_DIR}")
message(STATUS "[MuJoCo] Library: ${MUJOCO_LIBRARY} (Version: ${MUJOCO_VERSION_STR})")
message(STATUS "[proxsuite] Include: ${PROXSUITE_INCLUDE_DIR}")
message(STATUS "[proxsuite] Library dir: ${PROXSUITE_LIBRARY_DIR} (Commit: ${PROXSUITE_HASH_STR})")

# ---------------------------------------------------------------------------
# ROS 2 dependencies
# ---------------------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(ffw_spacemouse_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenGL REQUIRED)
find_package(Python3 COMPONENTS Interpreter REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GLFW REQUIRED IMPORTED_TARGET glfw3)
find_package(Boost REQUIRED)

find_package(proxsuite CONFIG REQUIRED
    PATHS ${PROXSUITE_INSTALL_DIR}/lib/cmake/proxsuite
    NO_DEFAULT_PATH
)

set(PROXSUITE_LINK_TARGET proxsuite::proxsuite)
if(TARGET proxsuite::proxsuite-vectorized)
    set(PROXSUITE_LINK_TARGET proxsuite::proxsuite-vectorized)
    message(STATUS "[proxsuite] Using vectorized target: ${PROXSUITE_LINK_TARGET}")
else()
    message(STATUS "[proxsuite] Using base target: ${PROXSUITE_LINK_TARGET}")
endif()

add_library(mujoco SHARED IMPORTED GLOBAL)
set_target_properties(mujoco PROPERTIES
    IMPORTED_LOCATION ${MUJOCO_LIBRARY}
    INTERFACE_INCLUDE_DIRECTORIES ${MUJOCO_INCLUDE_DIR}
)

# Generate service interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
    "srv/SolveCollisionNaive.srv"
    "srv/ToggleJointGroup.srv"
    "srv/SaveLoadPose.srv"
    "srv/SolveEePose.srv"
    "srv/FoldPlan.srv"
    "msg/CollisionCheck.msg"
    "msg/CollisionDebug.msg"
    "msg/SolverLiveState.msg"
    "msg/GoalConstraints.msg"
    "msg/SolverDebug.msg"
    DEPENDENCIES geometry_msgs sensor_msgs std_msgs
)

# ---------------------------------------------------------------------------
# Build nodes
# ---------------------------------------------------------------------------
# Shared IK solver library
add_library(ffw_ik_solver_lib src/ffw_ik_solver.cpp)
target_include_directories(ffw_ik_solver_lib
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_link_libraries(ffw_ik_solver_lib
    PUBLIC
        Eigen3::Eigen
        ${PROXSUITE_LINK_TARGET}
        mujoco
)

add_executable(ffw_ik_solver_test src/ffw_ik_solver_test.cpp)
target_include_directories(ffw_ik_solver_test PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(ffw_ik_solver_test
    ament_index_cpp
)
target_link_libraries(ffw_ik_solver_test
    ffw_ik_solver_lib
    mujoco
    PkgConfig::GLFW
    OpenGL::GL
)

# Offline replay of a recorded teleop session through IKSolver (cost-term A/B).
add_executable(ffw_ik_replay src/ffw_ik_replay.cpp)
target_include_directories(ffw_ik_replay PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(ffw_ik_replay ament_index_cpp)
target_link_libraries(ffw_ik_replay ffw_ik_solver_lib mujoco)

# Native auto-unstick planner (background threads in ffw_ik_solver_teleop) + its CLI
find_package(Threads REQUIRED)
add_library(ffw_unstick_planner STATIC src/unstick_planner.cpp)
target_include_directories(ffw_unstick_planner PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(ffw_unstick_planner ffw_ik_solver_lib mujoco Threads::Threads)
add_executable(unstick_planner_cli src/unstick_planner_cli.cpp)
target_link_libraries(unstick_planner_cli ffw_unstick_planner ffw_ik_solver_lib mujoco)

add_executable(ffw_ik_solver_teleop src/ffw_ik_solver_teleop.cpp)
target_include_directories(ffw_ik_solver_teleop PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(ffw_ik_solver_teleop
    rclcpp
    sensor_msgs
    geometry_msgs
    trajectory_msgs
    std_msgs
    std_srvs
    ament_index_cpp
    ffw_spacemouse_msgs
)
target_link_libraries(ffw_ik_solver_teleop
    ffw_unstick_planner
    ffw_ik_solver_lib
    mujoco
    PkgConfig::GLFW
    OpenGL::GL
)
rosidl_target_interfaces(ffw_ik_solver_teleop ${PROJECT_NAME} "rosidl_typesupport_cpp")

# Passive second solver: one-shot EE-pose queries against the live robot
# state, mirroring the primary's live settings. Never commands the robot.
add_executable(ffw_ik_shadow_solver src/ffw_ik_shadow_solver.cpp)
target_include_directories(ffw_ik_shadow_solver PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(ffw_ik_shadow_solver
    rclcpp
    sensor_msgs
    geometry_msgs
    ament_index_cpp
    tf2
    tf2_ros
)
target_link_libraries(ffw_ik_shadow_solver
    ffw_ik_solver_lib
    mujoco
)
rosidl_target_interfaces(ffw_ik_shadow_solver ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(ffw_workspace_explorer src/ffw_workspace_explorer.cpp)
target_include_directories(ffw_workspace_explorer PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(ffw_workspace_explorer
    ament_index_cpp
)
target_link_libraries(ffw_workspace_explorer
    ffw_ik_solver_lib
    mujoco
    Eigen3::Eigen
    pthread
)

add_executable(excitation_trajectory_search src/excitation_trajectory_search.cpp)
target_include_directories(excitation_trajectory_search PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(excitation_trajectory_search
    ament_index_cpp
)
target_link_libraries(excitation_trajectory_search
    mujoco
    Eigen3::Eigen
    pthread
)

add_executable(dependency_versions_example src/proxsuite_example.cpp)
target_compile_definitions(dependency_versions_example PRIVATE MUJOCO_STAMP_VERSION="${MUJOCO_VERSION_STR}")
ament_target_dependencies(dependency_versions_example
    ament_index_cpp
)
target_include_directories(dependency_versions_example PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(dependency_versions_example
    ${PROXSUITE_LINK_TARGET}
    mujoco
    PkgConfig::GLFW
    OpenGL::GL
    Eigen3::Eigen
)

# ---------------------------------------------------------------------------
# Install
# ---------------------------------------------------------------------------

# Install MuJoCo libraries with dynamic versioning
install(FILES
    ${MUJOCO_DIR}/lib/libmujoco.so
    ${MUJOCO_DIR}/lib/libmujoco.so.${MUJOCO_VERSION_STR}
    DESTINATION lib
)

# Install proxsuite shared libraries if present
file(GLOB PROXSUITE_SHARED_LIBS
    ${PROXSUITE_LIBRARY_DIR}/*.so
    ${PROXSUITE_LIBRARY_DIR}/*.so.*
)

if(PROXSUITE_SHARED_LIBS)
    install(FILES
        ${PROXSUITE_SHARED_LIBS}
        DESTINATION lib
    )
endif()

# Regenerate the IK solver's no-gripper-joint MuJoCo model from ffw_bg2.xml
# (the hand-edited source of truth) on every build, so fixes to ffw_bg2.xml
# can never silently drift out of sync with the model the solver actually
# loads. See 3rd_party/robotis_ffw/generate_no_gripper_joint.py for what it
# does and why.
set(FFW_BG2_SRC ${CMAKE_CURRENT_SOURCE_DIR}/3rd_party/robotis_ffw/ffw_bg2.xml)
set(FFW_BG2_NO_GRIPPER_GENERATOR
    ${CMAKE_CURRENT_SOURCE_DIR}/3rd_party/robotis_ffw/generate_no_gripper_joint.py)
set(FFW_BG2_NO_GRIPPER_OUT
    ${CMAKE_CURRENT_SOURCE_DIR}/3rd_party/robotis_ffw/ffw_bg2_large_margin_no_gripper_joint.xml)

add_custom_command(
    OUTPUT ${FFW_BG2_NO_GRIPPER_OUT}
    COMMAND ${Python3_EXECUTABLE} ${FFW_BG2_NO_GRIPPER_GENERATOR}
    DEPENDS ${FFW_BG2_SRC} ${FFW_BG2_NO_GRIPPER_GENERATOR}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/3rd_party/robotis_ffw
    COMMENT "Regenerating ffw_bg2_large_margin_no_gripper_joint.xml from ffw_bg2.xml"
    VERBATIM
)
add_custom_target(ffw_bg2_no_gripper_joint ALL
    DEPENDS ${FFW_BG2_NO_GRIPPER_OUT}
)

# ...and the no-finger variant from that (ik_scene:=scene_inverse_kinematic_no_finger.xml,
# spacemouse_unified_teleop no_finger:=true). See generate_no_finger.py.
set(FFW_RFFW_DIR ${CMAKE_CURRENT_SOURCE_DIR}/3rd_party/robotis_ffw)
add_custom_command(
    OUTPUT ${FFW_RFFW_DIR}/ffw_bg2_large_margin_no_finger.xml
           ${FFW_RFFW_DIR}/scene_inverse_kinematic_no_finger.xml
    COMMAND ${Python3_EXECUTABLE} ${FFW_RFFW_DIR}/generate_no_finger.py
    DEPENDS ${FFW_BG2_NO_GRIPPER_OUT} ${FFW_RFFW_DIR}/scene_inverse_kinematic.xml
            ${FFW_RFFW_DIR}/generate_no_finger.py
    WORKING_DIRECTORY ${FFW_RFFW_DIR}
    COMMENT "Regenerating the no-finger IK model"
    VERBATIM
)
add_custom_target(ffw_bg2_no_finger ALL
    DEPENDS ${FFW_RFFW_DIR}/ffw_bg2_large_margin_no_finger.xml
)

# ...and the SG2 SMTM solver model (ik_scene:=scene_inverse_kinematic_smtm.xml) from
# ffw_bg2_smtm.xml. ffw_bg2_smtm.xml itself comes from generate_smtm.py, which is run
# by hand. See generate_smtm_ik.py.
add_custom_command(
    OUTPUT ${FFW_RFFW_DIR}/ffw_bg2_smtm_large_margin_no_gripper_joint.xml
           ${FFW_RFFW_DIR}/scene_inverse_kinematic_smtm.xml
    COMMAND ${Python3_EXECUTABLE} ${FFW_RFFW_DIR}/generate_smtm_ik.py
    DEPENDS ${FFW_RFFW_DIR}/ffw_bg2_smtm.xml ${FFW_RFFW_DIR}/scene_inverse_kinematic.xml
            ${FFW_RFFW_DIR}/generate_smtm_ik.py
    WORKING_DIRECTORY ${FFW_RFFW_DIR}
    COMMENT "Regenerating the SG2 SMTM IK model"
    VERBATIM
)
add_custom_target(ffw_bg2_smtm_ik ALL
    DEPENDS ${FFW_RFFW_DIR}/ffw_bg2_smtm_large_margin_no_gripper_joint.xml
)

# Install 3rd party resources (XMLs, models)
install(DIRECTORY 3rd_party/robotis_ffw
    DESTINATION share/${PROJECT_NAME}/3rd_party
)

install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

# Auto-unstick planner (python, started by ffw_ik_solver_teleop when unstick_enabled)
install(DIRECTORY scripts/unstick/
    DESTINATION share/${PROJECT_NAME}/unstick
    PATTERN "__pycache__" EXCLUDE
)

install(PROGRAMS
    explore/plot_pareto_voxels.py
    explore/plot_pareto.py
    explore/process_workspace.py
    scripts/ik_solver_cli.py
    DESTINATION lib/${PROJECT_NAME}
)

# Install public headers and the solver library
install(DIRECTORY include/
    DESTINATION include
)

install(TARGETS ffw_ik_solver_lib
    EXPORT export_ffw_ik_solver_lib
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install built binaries
install(TARGETS unstick_planner_cli ffw_ik_solver_test ffw_ik_replay ffw_ik_solver_teleop ffw_ik_shadow_solver dependency_versions_example ffw_workspace_explorer excitation_trajectory_search
    DESTINATION lib/${PROJECT_NAME}
)

# Set RPATH so binaries can find libmujoco.so in the workspace 'lib' folder
set_target_properties(ffw_ik_solver_test ffw_ik_solver_teleop ffw_ik_shadow_solver dependency_versions_example ffw_workspace_explorer excitation_trajectory_search PROPERTIES
    INSTALL_RPATH "$ORIGIN/../../lib:$ORIGIN/.."
)

ament_export_include_directories(include)
ament_export_targets(export_ffw_ik_solver_lib HAS_LIBRARY_TARGET)

ament_package()
