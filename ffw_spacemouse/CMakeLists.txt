cmake_minimum_required(VERSION 3.8)
project(ffw_spacemouse)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(joy REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(ffw_spacemouse_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# ffw_collision_checker exports ffw_ik_solver_lib with proxsuite/mujoco in its link interface.
set(FFW_COLLISION_CHECKER_SRC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../ffw_collision_checker)
set(PROXSUITE_CONFIG_DIR ${FFW_COLLISION_CHECKER_SRC_DIR}/3rd_party/proxsuite/install/lib/cmake/proxsuite)
find_package(proxsuite CONFIG REQUIRED PATHS ${PROXSUITE_CONFIG_DIR} NO_DEFAULT_PATH)

if(NOT TARGET proxsuite::proxsuite-vectorized AND TARGET proxsuite::proxsuite)
  add_library(proxsuite::proxsuite-vectorized INTERFACE IMPORTED)
  target_link_libraries(proxsuite::proxsuite-vectorized INTERFACE proxsuite::proxsuite)
endif()

if(NOT TARGET mujoco)
  add_library(mujoco SHARED IMPORTED GLOBAL)
  set_target_properties(mujoco PROPERTIES
    IMPORTED_LOCATION ${FFW_COLLISION_CHECKER_SRC_DIR}/3rd_party/mujoco/lib/libmujoco.so
    INTERFACE_INCLUDE_DIRECTORIES ${FFW_COLLISION_CHECKER_SRC_DIR}/3rd_party/mujoco/include
  )
endif()

find_package(ffw_collision_checker REQUIRED)

# Build Arm teleop node (maps joystick → EE target pose for IK)
# joy_hand: goals in base_link; joy_hand_marker: goals anchored in marker_frame
foreach(arm_teleop joy_hand joy_hand_marker)
  add_executable(${arm_teleop} src/${arm_teleop}.cpp)
  target_include_directories(${arm_teleop} PRIVATE include)
  ament_target_dependencies(${arm_teleop} rclcpp sensor_msgs geometry_msgs trajectory_msgs joy ament_index_cpp ffw_collision_checker ffw_spacemouse_msgs tf2 tf2_ros tf2_geometry_msgs)
  target_link_libraries(${arm_teleop} Eigen3::Eigen)
  if(TARGET ffw_collision_checker::ffw_ik_solver_lib)
    target_link_libraries(${arm_teleop} ffw_collision_checker::ffw_ik_solver_lib)
  else()
    target_link_libraries(${arm_teleop} ffw_ik_solver_lib)
  endif()
endforeach()

# teleop_core: the only publisher of arm goals to the solver (MARKER_TELEOP_PLAN 0b)
add_executable(teleop_core src/teleop_core.cpp)
ament_target_dependencies(teleop_core rclcpp geometry_msgs std_msgs trajectory_msgs tf2 tf2_ros)
target_link_libraries(teleop_core Eigen3::Eigen)

# Build Base teleop node (maps joystick → cmd_vel + head)
add_executable(joy_base src/joy_base.cpp)
ament_target_dependencies(joy_base rclcpp sensor_msgs geometry_msgs trajectory_msgs)

# Install C++ executable
install(TARGETS
  joy_hand
  joy_hand_marker
  teleop_core
  joy_base
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python scripts
install(PROGRAMS
  scripts/connector_align_capture.py
  scripts/ee_orient_align.py
  scripts/explore_logitech.py
  scripts/identify_spacemice.py
  scripts/logitech_base_teleop.py
  scripts/pose_snapshot.py
  scripts/quest_pose_watchdog.py
  scripts/quest_to_ros2.py
  scripts/receiver_quest.py
  scripts/record_joint_motion.py
  scripts/test_buttons.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch and rviz files
install(DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
