add_compile_options(-std=c++11)
cmake_minimum_required(VERSION 3.0.2)
project(rec_gripper_rgmc)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  dynamixel_sdk
  message_generation
  message_runtime
  roscpp
  rospy
  std_msgs
  geometry_msgs
  soem
)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)

find_package(cmake_modules REQUIRED)

list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)

find_package(Eigen3 REQUIRED)

include_directories(${Eigen3_INCLUDE_DIRS})

add_definitions(${EIGEN_DEFINITIONS})

## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
catkin_python_setup()

################################################
## Declare ROS messages, services and actions ##
################################################

## To declare and build messages, services or actions from within this
## package, follow these steps:
## * Let MSG_DEP_SET be the set of packages whose message types you use in
##   your messages/services/actions (e.g. std_msgs, actionlib_msgs, ...).
## * In the file package.xml:
##   * add a build_depend tag for "message_generation"
##   * add a build_depend and a exec_depend tag for each package in MSG_DEP_SET
##   * If MSG_DEP_SET isn't empty the following dependency has been pulled in
##     but can be declared for certainty nonetheless:
##     * add a exec_depend tag for "message_runtime"
## * In this file (CMakeLists.txt):
##   * add "message_generation" and every package in MSG_DEP_SET to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * add "message_runtime" and every package in MSG_DEP_SET to
##     catkin_package(CATKIN_DEPENDS ...)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate messages in the 'msg' folder
add_message_files(
  DIRECTORY msg
  FILES
  gripper_command.msg
  suction_cmd.msg
  finger_rotation_cmd.msg
  finger_grasping_cmd.msg
  ftsensorMsg.msg
)

generate_messages(
   DEPENDENCIES
   std_msgs
)

# catkin_package(
#   INCLUDE_DIRS include
#   CATKIN_DEPENDS roscpp std_msgs message_runtime
#   LIBRARIES elmo_ethercat elmo_cest_tt testmain
#   DEPENDS system_lib Eigen3
# )
## Generate actions in the 'action' folder
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

## Generate added messages and services with any dependencies listed here
# generate_messages(
#   DEPENDENCIES
#   std_msgs
# )

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
# generate_dynamic_reconfigure_options(
#   cfg/DynReconf1.cfg
#   cfg/DynReconf2.cfg
# )

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp std_msgs message_runtime message_generation dynamixel_sdk rospy
  LIBRARIES rec_gripper_rgmc dynamixel_workbench_toolbox elmo_ethercat elmo_cest_tt testmain
  DEPENDS system_lib Eigen3
)



set(Yoon_force_control_dir ${CMAKE_SOURCE_DIR}/rec_gripper_rgmc/include/Yoon_force_control)
set(Yoon_filters_dir ${CMAKE_SOURCE_DIR}/rec_gripper_rgmc/include/Yoon_filters)
set(Yoon_LIB Yoon_force_control Yoon_filters)

add_subdirectory(${Yoon_force_control_dir})
# add_subdirectory(${Yoon_filters_dir})
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/include/Yoon_filters)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
    include
    ${Boost_INCLUDE_DIR} ${catkin_INCLUDE_DIRS}
    /usr/xenomai/include
    /usr/xenomai/include/cobalt
    ${CMAKE_SOURCE_DIR/dynamixel_workbench_toolbox}
    ${dynamixel_workbench_toolbox}
    ${Yoon_force_control_dir}
    ${Yoon_filters_dir}
)

link_directories(
    ${catkin_LIB_DIRS} lib
    /usr/xenomai/lib
)

link_libraries(
    alchemy
    cobalt	
    pthread  
)

execute_process(COMMAND /usr/xenomai/bin/xeno-config --posix --alchemy --cflags OUTPUT_VARIABLE XENO_CFLAGS OUTPUT_STRIP_TRAILING_WHITESPACE)
execute_process(COMMAND /usr/xenomai/bin/xeno-config --posix --alchemy --ldflags OUTPUT_VARIABLE XENO_LDFLAGS OUTPUT_STRIP_TRAILING_WHITESPACE)

SET(CMAKE_CXX_FLAGS  "${CMAKE_CXX_FLAGS}${XENO_CFLAGS}")
SET(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${XENO_LDFLAGS}")

add_library(rec_gripper_rgmc
  src/dynamixel_workbench_toolbox/dynamixel_item.cpp
  src/dynamixel_workbench_toolbox/dynamixel_driver.cpp
  src/dynamixel_workbench_toolbox/dynamixel_tool.cpp
  src/dynamixel_workbench_toolbox/dynamixel_workbench.cpp
)

add_executable(rec_suction_main src/rec_suc_main.cpp include/Elmo_EtherCAT.cpp include/yontrj.cpp)
add_dependencies(rec_suction_main ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(rec_suction_main ${catkin_LIBRARIES} ${Eigen3_LIBRARIES} ${Yoon_LIB})

## For operating only suction
add_executable(remote_rec_suction src/remote_rec_suction.cpp)
add_dependencies(remote_rec_suction ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(remote_rec_suction ${catkin_LIBRARIES} )

add_executable(rec_finger_rotation src/rec_finger_rotation.cpp)
add_dependencies(rec_finger_rotation ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(dynamixel_workbench_toolbox ${catkin_EXPORTED_TARGETS})

## For operating only figner
add_executable(remote_rec_finger src/remote_rec_finger.cpp)
add_dependencies(remote_rec_finger ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(command_bridge src/command_bridge.cpp)
add_dependencies(command_bridge ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(command_bridge ${catkin_LIBRARIES} )


add_executable(temp_pub_rec_gripper src/temp_pub.cpp)
add_dependencies(temp_pub_rec_gripper ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(temp_pub_rec_gripper ${catkin_LIBRARIES} )


## Declare a C++ library
# add_library(${PROJECT_NAME}
#   src/${PROJECT_NAME}/rec_gripper_rgmc.cpp
# )

## Add cmake target dependencies of the library
## as an example, code may need to be generated before libraries
## either from message generation or dynamic reconfigure
# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Declare a C++ executable
## With catkin_make all packages are built within a single CMake context
## The recommended prefix ensures that target names across packages don't collide
# add_executable(${PROJECT_NAME}_node src/rec_gripper_rgmc_node.cpp)

## Rename C++ executable without prefix
## The above recommended prefix causes long target names, the following renames the
## target back to the shorter version for ease of user use
## e.g. "rosrun someones_pkg node" instead of "rosrun someones_pkg someones_pkg_node"
# set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME node PREFIX "")

## Add cmake target dependencies of the executable
## same as for the library above
# add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against
# target_link_libraries(${PROJECT_NAME}_node
#   ${catkin_LIBRARIES}
# )

target_link_libraries(remote_rec_finger
#${catkin_LIBRARIES}
LINK_PUBLIC dynamixel_workbench_toolbox
)
target_link_libraries(rec_finger_rotation
#${catkin_LIBRARIES}
LINK_PUBLIC dynamixel_workbench_toolbox
)
target_link_libraries(rec_gripper_rgmc ${catkin_LIBRARIES})

#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Mark executable scripts (Python etc.) for installation
## in contrast to setup.py, you can choose the destination
catkin_install_python(
 PROGRAMS nodes/message_info_service.py nodes/serial_node.py
 DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Mark executables for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_executables.html
# install(TARGETS ${PROJECT_NAME}_node
#   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark libraries for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_libraries.html
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

## Mark cpp header files for installation
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#   FILES_MATCHING PATTERN "*.h"
#   PATTERN ".svn" EXCLUDE
)

## Mark other files for installation (e.g. launch and bag files, etc.)
# install(FILES
#   # myfile1
#   # myfile2
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )

#############
## Testing ##
#############

set(HEADER_FILES ${CMAKE_SOURCE_DIR}/dynamixel_workbench_toolbox/dynamixel_workbench.h)

## Add gtest based cpp test target and link libraries
# catkin_add_gtest(${PROJECT_NAME}-test test/test_rec_gripper_rgmc.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)
