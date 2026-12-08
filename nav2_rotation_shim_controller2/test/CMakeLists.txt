# tests
find_package(nav2_controller REQUIRED)

ament_add_gtest(test_shim_controller2
  test_shim_controller2.cpp
)
ament_target_dependencies(test_shim_controller2
  ${dependencies}
  nav2_controller
)
target_link_libraries(test_shim_controller2
  ${library_name}
)
