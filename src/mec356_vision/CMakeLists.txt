cmake_minimum_required(VERSION 3.8)
project(mec356_vision)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Lab 4: custom messages -> mec356_vision/msg/BBox, mec356_vision/msg/BBoxArray
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BBox.msg"
  "msg/BBoxArray.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

install(DIRECTORY launch config models media DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/image_publisher
  scripts/detection_node
  scripts/detection_recorder
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/vision_core.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_vision_core test/test_vision_core.py)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
