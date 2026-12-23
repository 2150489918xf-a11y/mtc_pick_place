cmake_minimum_required(VERSION 3.16)
project(mtc_pick_place)
find_package(ament_cmake REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_executable(m0_plan src/m0_plan.cpp)
target_compile_features(m0_plan PRIVATE cxx_std_17)
target_compile_options(m0_plan PRIVATE -Wall -Wextra)
target_link_libraries(m0_plan PRIVATE
  moveit_task_constructor_core::moveit_task_constructor_core_stages
  nlohmann_json::nlohmann_json)

add_library(mtc_preview_panel SHARED src/preview_panel.cpp)
target_compile_features(mtc_preview_panel PRIVATE cxx_std_17)
ament_target_dependencies(mtc_preview_panel rclcpp pluginlib rviz_common std_msgs)
target_link_libraries(mtc_preview_panel Qt5::Widgets)
pluginlib_export_plugin_description_file(rviz_common preview_plugin.xml)

install(TARGETS m0_plan DESTINATION lib/${PROJECT_NAME})
install(TARGETS mtc_preview_panel LIBRARY DESTINATION lib)
install(PROGRAMS ros2/m2_preview.py DESTINATION lib/${PROJECT_NAME} RENAME m2_preview)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()
