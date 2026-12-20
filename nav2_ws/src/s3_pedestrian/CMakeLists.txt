cmake_minimum_required(VERSION 3.5)
project(s3_pedestrian)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PedestrianState.msg"
  DEPENDENCIES std_msgs geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)

add_library(s3_crossing SHARED src/crossing.cpp)
target_compile_features(s3_crossing PRIVATE cxx_std_17)
ament_target_dependencies(s3_crossing gazebo_dev gazebo_ros rclcpp std_srvs)
rosidl_target_interfaces(s3_crossing ${PROJECT_NAME} "rosidl_typesupport_cpp")
install(TARGETS s3_crossing LIBRARY DESTINATION lib)
ament_python_install_package(s3_scene)
install(DIRECTORY launch models DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/tracks.py scripts/check_crossing.py scripts/check_warehouse.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_tracks test/test_tracks.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts)
endif()

ament_package()
