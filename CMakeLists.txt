cmake_minimum_required(VERSION 3.0.2)
project(epygo_debug)
find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS
  scripts/epygo_debug
  scripts/epygo_joint_states
  scripts/epygo_viz
  scripts/epygo_play
  scripts/epygo_csv_bag
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch rviz plotjuggler DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_csv_bag.py)
  catkin_add_nosetests(test/test_play.py)
  catkin_add_nosetests(test/test_viz.py)
  catkin_add_nosetests(test/test_runtime.py)
endif()
