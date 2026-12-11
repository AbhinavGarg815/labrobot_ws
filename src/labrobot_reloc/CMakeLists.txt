cmake_minimum_required(VERSION 3.8)
project(labrobot_reloc)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Learned relocalisation: place retrieval, feature matching, PnP pose and gates.
ament_python_install_package(${PROJECT_NAME})

install(
  PROGRAMS scripts/reloc_shadow.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_pose test/test_pose.py)
  ament_add_pytest_test(test_relocaliser test/test_relocaliser.py)
  ament_add_pytest_test(test_views test/test_views.py)
endif()

ament_package()
