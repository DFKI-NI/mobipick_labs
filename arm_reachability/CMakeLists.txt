cmake_minimum_required(VERSION 3.0.2)
project(arm_reachability)

find_package(catkin REQUIRED COMPONENTS message_generation geometry_msgs)
catkin_python_setup()

add_service_files(FILES LineReachability.srv)
generate_messages(DEPENDENCIES geometry_msgs)

catkin_package(CATKIN_DEPENDS message_runtime geometry_msgs)

catkin_install_python(PROGRAMS nodes/arm_reachability_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test)
endif()
