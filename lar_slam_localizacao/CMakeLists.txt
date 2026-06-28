cmake_minimum_required(VERSION 3.0.2)
project(lar_slam_localizacao)

find_package(catkin REQUIRED COMPONENTS
  rospy std_msgs nav_msgs sensor_msgs geometry_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/gt_odom.py
  scripts/amcl_metrics.py
  scripts/compare_amcl.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config maps rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
