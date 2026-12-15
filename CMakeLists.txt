cmake_minimum_required(VERSION 3.0.2)
project(underwater_obstacle_avoidance)

find_package(catkin REQUIRED COMPONENTS message_generation std_msgs)
catkin_python_setup()
add_message_files(FILES Phase0Goal.msg)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(CATKIN_DEPENDS message_runtime std_msgs)

catkin_install_python(PROGRAMS scripts/template_pid_controller.py scripts/navigate.py
  scripts/phase0_input_monitor.py scripts/phase0_replay.py scripts/phase1_replay.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch worlds urdf config models licenses
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(FILES README.md dependencies.repos NOTICE.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
