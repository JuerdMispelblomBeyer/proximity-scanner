cmake_minimum_required(VERSION 3.8)
project(proximity_scanner_rviz)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(proximity_scanner_interfaces REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)

# The display declares Qt slots, so moc has to process its header.
set(CMAKE_AUTOMOC ON)

add_library(proximity_scanner_rviz SHARED
        include/proximity_scanner_rviz/directional_clearance_display.hpp
        src/directional_clearance_display.cpp)
target_include_directories(proximity_scanner_rviz PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>)
target_compile_features(proximity_scanner_rviz PUBLIC cxx_std_17)
target_link_libraries(proximity_scanner_rviz Qt5::Widgets)
# RViz unloads plugin libraries before it destroys its ROS node, which still holds the control block of the display's
# subscription, whose code lives in this library. Keep the library loaded so RViz does not crash on exit. (GCC builds
# happen to stay loaded because of their GNU unique symbols; Clang builds do not.)
target_link_options(proximity_scanner_rviz PRIVATE -Wl,-z,nodelete)
ament_target_dependencies(
        proximity_scanner_rviz
        pluginlib
        proximity_scanner_interfaces
        rviz_common
        rviz_rendering
)

# Lets RViz find the display through pluginlib.
pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

install(TARGETS proximity_scanner_rviz
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)

ament_package()
