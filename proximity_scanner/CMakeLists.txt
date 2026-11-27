cmake_minimum_required(VERSION 3.8)
project(proximity_scanner)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(proximity_scanner_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)

# The node is a component library so it can share a container (and intra-process messages) with
# the Velodyne nodes. rclcpp_components also generates a standalone executable for running it alone.
add_library(proximity_scanner_component SHARED src/proximity_scanner.cpp)
target_include_directories(proximity_scanner_component PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>)
target_compile_features(proximity_scanner_component PUBLIC cxx_std_17)
ament_target_dependencies(
        proximity_scanner_component
        geometry_msgs
        proximity_scanner_interfaces
        rclcpp
        rclcpp_components
        sensor_msgs
)

rclcpp_components_register_node(
        proximity_scanner_component
        PLUGIN "proximity_scanner::ProximityScanner"
        EXECUTABLE proximity_scanner_node
)

install(TARGETS proximity_scanner_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)

if (BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    # the following line skips the linter which checks for copyrights
    # comment the line when a copyright and license is added to all source files
    set(ament_cmake_copyright_FOUND TRUE)
    # the following line skips cpplint (only works in a git repo)
    # comment the line when this package is in a git repo and when
    # a copyright and license is added to all source files
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
endif ()

ament_package()
