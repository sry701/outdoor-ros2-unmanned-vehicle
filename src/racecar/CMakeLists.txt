cmake_minimum_required(VERSION 3.5)
project(racecar)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
include_directories(${tf2_ros_INCLUDE_DIRS})
find_package(tf2_geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav2_amcl REQUIRED)
find_package(action_msgs REQUIRED)

find_package(image_transport REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

set(dependencies
  geometry_msgs
  sensor_msgs
  rclcpp
  std_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  nav_msgs
  message_filters
  ament_cmake
  nav2_amcl 
  action_msgs
  image_transport
  cv_bridge
  OpenCV
)

# Include Cpp "include" directory
include_directories(include)

# Create Cpp executable
# add_executable(car_controller_new src/car_controller_new.cpp)
add_executable(laser_2d_new src/laser_2d_new.cpp)
add_executable(my_car_control_new src/my_car_control_new.cpp)
add_executable(scan_node src/scan_node.cpp)
add_executable(car_control_all src/car_control_all.cpp)
add_executable(lx10 src/lx10.cpp)
#add_executable(demo01_detect_a_b src/demo01_detect_a_b.cpp)
add_executable(demo02_yellow src/demo02_yellow.cpp)
add_executable(dingwei src/dingwei.cpp)
add_executable(car_yellow_pid src/car_yellow_pid.cpp)
add_executable(zhuizong src/zhuizong.cpp)
add_executable(zhuanjiao src/zhuanjiao.cpp)

# ament_target_dependencies(car_controller_new ${dependencies})
ament_target_dependencies(laser_2d_new ${dependencies})
ament_target_dependencies(my_car_control_new ${dependencies})
ament_target_dependencies(scan_node ${dependencies})
ament_target_dependencies(car_control_all ${dependencies})
ament_target_dependencies(lx10  rclcpp sensor_msgs geometry_msgs nav_msgs std_msgs)
#ament_target_dependencies(demo01_detect_a_b ${dependencies})
ament_target_dependencies(demo02_yellow ${dependencies})
ament_target_dependencies(dingwei ${dependencies})
ament_target_dependencies(car_yellow_pid ${dependencies})
ament_target_dependencies(zhuizong ${dependencies})
ament_target_dependencies(zhuanjiao ${dependencies}) 

#target_include_directories(demo01_detect_a_b PUBLIC ${OpenCV_INCLUDE_DIRS})
#target_link_libraries(demo01_detect_a_b ${OpenCV_LIBS})
target_include_directories(demo02_yellow PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(demo02_yellow ${OpenCV_LIBS})
# Install Cpp executables
install(TARGETS
#  car_controller_new
  laser_2d_new
  my_car_control_new
  scan_node
  car_control_all
  lx10
  demo02_yellow
  dingwei
  car_yellow_pid
  zhuizong
  zhuanjiao
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python modules
ament_python_install_package(${PROJECT_NAME})

target_include_directories(lx10 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
  

  
  

# Install Python executables
install(PROGRAMS
  scripts/racecar_teleop.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/map_sco.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/open.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/goal_loop1.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/poseinitial.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/kill.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/goal_loop.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/pengzhang.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/get.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/detct.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/go.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/goal_l.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/camer.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/line_follow2.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY
  maps
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY 
  launch
  DESTINATION share/${PROJECT_NAME}
)



if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/demo02_yellow)
  install(DIRECTORY demo02_yellow DESTINATION share/${PROJECT_NAME})
endif()

ament_package()