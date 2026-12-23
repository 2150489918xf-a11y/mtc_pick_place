cmake_minimum_required(VERSION 3.16)
project(mtc_pick_place)
find_package(ament_cmake REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(nlohmann_json REQUIRED)

add_executable(m0_plan src/m0_plan.cpp)
add_executable(m1_plan src/m1_plan.cpp)
target_compile_features(m0_plan PRIVATE cxx_std_17)
target_compile_features(m1_plan PRIVATE cxx_std_17)
target_compile_options(m0_plan PRIVATE -Wall -Wextra)
target_compile_options(m1_plan PRIVATE -Wall -Wextra)
foreach(target m0_plan m1_plan)
  target_link_libraries(${target} PRIVATE
    moveit_task_constructor_core::moveit_task_constructor_core_stages
    nlohmann_json::nlohmann_json)
endforeach()
install(TARGETS m0_plan m1_plan DESTINATION lib/${PROJECT_NAME})
ament_package()
