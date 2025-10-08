cmake_minimum_required(VERSION 3.8)
project(my_awesome_package)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(image_transport REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(diagnostic_updater REQUIRED)

# Find MVS SDK
find_library(MVS_CAMERA_LIB 
  NAMES MvCameraControl
  PATHS 
    "$ENV{MVS_HOME}/Development/Libraries/win64"
    "C:/Program Files (x86)/Common Files/MVS/Runtime/x64"
    "/opt/MVS/Development/Libraries/x64"
  DOC "Path to MVS SDK library"
)

find_path(MVS_INCLUDE_DIR
  NAMES MvCameraControl.h
  PATHS
    "$ENV{MVS_HOME}/Development/Includes"
    "/opt/MVS/Development/Includes"
  DOC "Path to MVS SDK include directory"
)

if(NOT MVS_CAMERA_LIB)
  message(WARNING "MVS SDK library not found. Please set MVS_HOME environment variable.")
endif()

if(NOT MVS_INCLUDE_DIR)
  message(WARNING "MVS SDK include directory not found. Please set MVS_HOME environment variable.")
endif()

# Add include directories
include_directories(
  include
  ${MVS_INCLUDE_DIR}
)

# Create library
add_library(${PROJECT_NAME} SHARED
  src/mvs_controller.cpp
  src/hik_camera_node.cpp
)

# Specify libraries to link against
target_link_libraries(${PROJECT_NAME}
  ${rclcpp_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
  ${std_msgs_LIBRARIES}
  ${std_srvs_LIBRARIES}
  ${image_transport_LIBRARIES}
  ${camera_info_manager_LIBRARIES}
  ${diagnostic_updater_LIBRARIES}
  ${MVS_CAMERA_LIB}
)

# Add compiler definitions
target_compile_definitions(${PROJECT_NAME} 
  PRIVATE 
    HIK_CAMERA_BUILD_DLL
    MV_LIBRARY_STATIC
)

# Install targets
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install include files
install(DIRECTORY include/
  DESTINATION include
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Install config files
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Install node executable
install(TARGETS ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
