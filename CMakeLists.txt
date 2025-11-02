cmake_minimum_required(VERSION 2.8.3)
project(srl_dstar_lite)

ADD_DEFINITIONS(-std=c++17) # C++ 17 is required

# Ensure modern C++ standard is requested in a way CMake understands.
# This helps other packages in the workspace that rely on the cache/flags
# (forces the cache entries so later packages see the setting).
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Force the compiler flag in the cache as a fallback for packages that don't
# use CMAKE_CXX_STANDARD properly. Also silence deprecated-header warnings.
if(NOT "${CMAKE_CXX_FLAGS}" MATCHES "-std=c\\+\\+17")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -Wno-deprecated" CACHE STRING "Default C++ flags" FORCE)
endif()

# Also add compile options for targets created in this file.
add_compile_options(-std=c++17 -Wno-deprecated)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_core
  nav_msgs
  pluginlib
  costmap_2d
  roscpp
  rospy
  std_msgs
  tf
  visualization_msgs
)

find_package(cmake_modules REQUIRED)

FIND_PACKAGE(Eigen REQUIRED)
FIND_PACKAGE(Boost REQUIRED)

catkin_package(

  CATKIN_DEPENDS
    geometry_msgs
    nav_core
    nav_msgs
    roscpp
    rospy
    std_msgs
    tf
    visualization_msgs
    costmap_2d
    pluginlib
  LIBRARIES
    srl_dstar_lite
)

###########
## Build ##
###########
include_directories(${Eigen_INCLUDE_DIRS})

include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/include/
  ${CMAKE_CURRENT_SOURCE_DIR}/src/
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${catkin_INCLUDE_DIRS}
)

set(SOURCES
    src/srl_dstar_lite.cpp
    include/srl_dstar_lite/costmap_model.cpp
    src/dstar.cpp
    include/srl_dstar_lite/pathSplineSmoother/pathSplineSmoother.cpp
)

# Plugin
add_library(srl_dstar_lite  ${SOURCES_RRT} ${SOURCES})

target_link_libraries(srl_dstar_lite ${catkin_LIBRARIES} ${BOOST_LIBRARIES} )

add_dependencies(srl_dstar_lite srl_dstar_lite_gencfg ${catkin_EXPORTED_TARGETS})

add_dependencies(srl_dstar_lite nav_msgs_gencpp)


install(TARGETS srl_dstar_lite
       ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
       LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}

       )

install(FILES srl_dstar_lite_plugin.xml
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)


install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  PATTERN ".svn" EXCLUDE
)
