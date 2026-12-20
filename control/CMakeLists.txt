cmake_minimum_required(VERSION 3.8)
project(control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)  

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
	control/mppi_controller.py
	control/pure_pursuit.py
	control/lidar_cone_obstacles.py
	DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config/
	DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY launch/
	DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()
