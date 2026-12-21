cmake_minimum_required(VERSION 2.8.3)
project(livox_laser_simulation)

## Compile as C++11, supported in ROS Kinetic and newer
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  roslib
  tf
  sensor_msgs
  std_msgs
  message_generation
)

find_package(gazebo REQUIRED)
find_package(PCL REQUIRED)
find_package(Protobuf REQUIRED)
include_directories(${GAZEBO_INCLUDE_DIRS})
add_message_files(FILES
    CustomPoint.msg
    CustomMsg.msg
  #   Message2.msg
  )

generate_messages(DEPENDENCIES
  std_msgs
)
#To solve the error which gazebo does not handle the include file well, we must add this line.
include_directories(/usr/include/)

link_directories(${GAZEBO_LIBRARY_DIRS})

#This is designed for whose proto installed in system is not 2.6. We can install the version of proto in local dir
#include_directories(/home/lfc/proto/include/)
#link_directories(/home/lfc/proto/lib/)

include_directories(
         include
        ${catkin_INCLUDE_DIRS}
        ${PCL_INCLUDE_DIRS}
)

catkin_package(
        INCLUDE_DIRS include
        LIBRARIES livox_laser_simulation livox_point_cloud_sink
        CATKIN_DEPENDS tf
)

add_library(livox_point_cloud_sink SHARED src/point_cloud_sink.cpp)

add_library(livox_laser_simulation SHARED src/livox_points_plugin.cpp src/livox_ode_multiray_shape.cpp)
target_link_libraries(livox_laser_simulation ${catkin_LIBRARIES} RayPlugin livox_point_cloud_sink)
# Wait till custom messages from current package are built
add_dependencies(livox_laser_simulation livox_laser_simulation_generate_messages_cpp)

target_link_libraries(livox_laser_simulation protobuf::libprotobuf)

install(TARGETS livox_laser_simulation livox_point_cloud_sink
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY scan_mode/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scan_mode
)

# ############
# # Testing ##
# ############
option(BUILD_TESTS "Builds unit tests" ON)
option(INSTALL_TESTS "Installs testing files" OFF)

if(BUILD_TESTS)
  add_executable(TestPointCloudSink test/test_point_cloud_sink.cpp)
  target_link_libraries(TestPointCloudSink livox_point_cloud_sink gtest_main)
endif()


if(INSTALL_TESTS)
  install(TARGETS
    gtest
    gtest_main
    TestPointCloudSink

    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
endif()
