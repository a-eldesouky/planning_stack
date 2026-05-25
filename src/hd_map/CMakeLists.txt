cmake_minimum_required(VERSION 3.10)
project(hd_map)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake      REQUIRED)
find_package(rclcpp            REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs     REQUIRED)
find_package(std_msgs          REQUIRED)
find_package(lanelet2_core          REQUIRED)
find_package(lanelet2_io            REQUIRED)
find_package(lanelet2_projection    REQUIRED)
find_package(lanelet2_routing       REQUIRED)
find_package(lanelet2_traffic_rules REQUIRED)

add_library(hd_map_lib SHARED
    src/hd_map.cpp
    src/lanelet2_loader.cpp
)

target_include_directories(hd_map_lib PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(hd_map_lib PUBLIC
    lanelet2_core
    lanelet2_io
    lanelet2_projection
    lanelet2_routing
    lanelet2_traffic_rules
)

add_executable(hd_map_visualizer_node
    src/hd_map_visualizer_node.cpp
)

target_include_directories(hd_map_visualizer_node PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(hd_map_visualizer_node
    hd_map_lib
)

ament_target_dependencies(hd_map_visualizer_node
    rclcpp
    visualization_msgs
    geometry_msgs
    std_msgs
)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    find_package(ament_index_cpp   REQUIRED)

    ament_add_gtest(test_lanelet2_map
        tests/test_lanelet2_map.cpp
    )

    target_link_libraries(test_lanelet2_map
        hd_map_lib
    )

    ament_target_dependencies(test_lanelet2_map
        ament_index_cpp
    )
endif()

install(TARGETS hd_map_lib
    EXPORT  hd_map_libTargets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)

install(TARGETS hd_map_visualizer_node
    DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
    DESTINATION include
)

install(DIRECTORY maps/
    DESTINATION share/${PROJECT_NAME}/maps
)

install(DIRECTORY launch/
    DESTINATION share/${PROJECT_NAME}/launch
    OPTIONAL
)

ament_export_targets(hd_map_libTargets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(hd_map_lib)
ament_export_dependencies(lanelet2_core lanelet2_io lanelet2_projection
    lanelet2_routing lanelet2_traffic_rules)

ament_package()