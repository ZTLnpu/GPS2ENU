cmake_minimum_required(VERSION 3.0.2)
project(gps2enu)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
)

catkin_package()

#上面find package的头文件路径，
#展开后实际是/usr/include/ros-<distro>/roscpp, /usr/include/ros-<distro>/sensor_msgs,
#/usr/include/ros-<distro>/geometry_msgs这些头文件的路径
include_directories(${catkin_INCLUDE_DIRS})

add_executable(gps2enu gps2enu.cpp)#编译gps2enu.cpp文件，生成可执行文件gps2enu

#catkin_LIBRARIES是上面find package的库文件的路径
#展开后实际是/usr/lib/x86_64-linux-gnu/libroscpp.so,
#/usr/lib/x86_64-linux-gnu/libsensor_msgs.so,
#/usr/lib/x86_64-linux-gnu/libgeometry_msgs.so这些库文件的路径
target_link_libraries(gps2enu ${catkin_LIBRARIES})

#find_package    → catkin 去找依赖，找到后填充两个变量
#├── catkin_INCLUDE_DIRS  （头文件在哪）
#└── catkin_LIBRARIES     （库文件在哪）
