cmake_minimum_required(VERSION 3.5)
project(s4_prediction)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PredictionStep.msg"
  "msg/PedestrianPrediction.msg"
  "msg/PredictionFrame.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_python_install_package(s4_core)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/predict.py scripts/check_prediction.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_s4 test/test_s4.py
    ENV MPLBACKEND=Agg MPLCONFIGDIR=${CMAKE_CURRENT_BINARY_DIR}/mpl)
endif()
ament_package()
