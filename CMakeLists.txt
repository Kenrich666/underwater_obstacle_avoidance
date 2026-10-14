cmake_minimum_required(VERSION 3.0.2)
project(underwater_obstacle_avoidance)

find_package(catkin REQUIRED)
catkin_package()

catkin_install_python(PROGRAMS scripts/template_pid_controller.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch worlds urdf config models licenses
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(FILES README.md dependencies.repos NOTICE.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
