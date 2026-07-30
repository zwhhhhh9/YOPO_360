cmake_minimum_required(VERSION 3.0.2)
project(yopo_rviz_plugins)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  diagnostic_msgs
  geometry_msgs
  pluginlib
  roscpp
  rviz
  tf
)

catkin_package(
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS diagnostic_msgs geometry_msgs pluginlib roscpp rviz tf
)

if(rviz_QT_VERSION VERSION_LESS "5")
  find_package(Qt4 ${rviz_QT_VERSION} EXACT REQUIRED QtCore QtGui)
  include(${QT_USE_FILE})
  qt4_wrap_cpp(MOC_FILES src/flight_status_panel.h src/goal_tool.h src/pose_tool.h)
else()
  find_package(Qt5 ${rviz_QT_VERSION} EXACT REQUIRED Core Widgets)
  set(QT_LIBRARIES Qt5::Widgets)
  qt5_wrap_cpp(MOC_FILES src/flight_status_panel.h src/goal_tool.h src/pose_tool.h)
endif()

add_definitions(-DQT_NO_KEYWORDS)

include_directories(${catkin_INCLUDE_DIRS})

add_library(${PROJECT_NAME}
  src/flight_status_panel.cpp
  src/pose_tool.cpp
  src/goal_tool.cpp
  ${MOC_FILES}
)

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${QT_LIBRARIES}
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES plugin_description.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
