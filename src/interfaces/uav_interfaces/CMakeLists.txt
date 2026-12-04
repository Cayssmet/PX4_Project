cmake_minimum_required(VERSION 3.8)
project(uav_interfaces VERSION 2.0.0)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# v4：彻底清空旧 D 题 / 凌霄 V1/V2 遗留消息与服务，只生成这 6 个干净的消息。
# 新增 .msg 时必须同步加入本列表；本包已经没有任何 .srv。
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FlightStatus.msg"
  "msg/FlightCommand.msg"
  "msg/CarCommand.msg"
  "msg/MissionStatus.msg"
  "msg/VisionState.msg"
  "msg/VisionCommand.msg"
  DEPENDENCIES builtin_interfaces std_msgs
)

# 下游功能包在运行时需要加载生成的类型支持库。
ament_export_dependencies(rosidl_default_runtime)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # 这个测试会实际包含生成后的 C++ 头文件，能够发现接口没有正确生成或字段不一致。
  ament_add_gtest(test_generated_interfaces test/test_generated_interfaces.cpp)
  if(TARGET test_generated_interfaces)
    rosidl_get_typesupport_target(cpp_typesupport_target
      ${PROJECT_NAME} "rosidl_typesupport_cpp")
    target_link_libraries(test_generated_interfaces "${cpp_typesupport_target}")
  endif()
endif()

ament_package()
