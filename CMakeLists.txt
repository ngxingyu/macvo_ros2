cmake_minimum_required(VERSION 3.8)
project(macvo_ros2)

# Find ament and Python runtime
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

# Install the python package
ament_python_install_package(${PROJECT_NAME})

# Install the resource index file used by ament (resource/<package_name>) if present
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/resource/${PROJECT_NAME}")
  install(FILES resource/${PROJECT_NAME}
    DESTINATION share/ament_index/resource_index/packages)
endif()

# Install package.xml to share/<package>
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/package.xml")
  install(FILES package.xml DESTINATION share/${PROJECT_NAME})
endif()

# Install model files declared in the original setup.py
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/Model/MACVO_FrontendCov.pth")
  install(FILES
    Model/MACVO_FrontendCov.pth
    Model/MACVO_posenet.pkl
    DESTINATION share/${PROJECT_NAME}/model)
endif()

# Install additional data directories that were collected by setup.py (src, config)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/macvo_ros2/config")
  install(DIRECTORY macvo_ros2/config/ DESTINATION share/${PROJECT_NAME}/config)
endif()

# install executable scripts
install(PROGRAMS
  macvo_ros2/MACVO.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
