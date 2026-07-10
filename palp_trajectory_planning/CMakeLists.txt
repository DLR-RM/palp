cmake_minimum_required(VERSION 3.0.2)
project(palp_trajectory_planning)

# Load catkin and all dependencies required for this package
find_package(catkin REQUIRED
             COMPONENTS actionlib
                        angles
                        dynamic_reconfigure
                        geometry_msgs
                        grid_map_ros
                        message_generation
                        nav_msgs
                        octomap_msgs
                        octomap_ros
                        pcl_conversions
                        pcl_ros
                        rmc_control_msgs
                        rmc_local_mapping
                        roscpp
                        rosparam_handler
                        sensor_msgs
                        std_msgs
                        trajectory_msgs
                        tf
                        tf2
                        tf2_geometry_msgs
                        tf2_ros
                        visualization_msgs)
include_directories(${catkin_INCLUDE_DIRS})

find_package(Boost REQUIRED
        COMPONENTS thread)
find_package(Threads REQUIRED)
include_directories(${BOOST_INCLUDE_DIRS})

find_package(Eigen REQUIRED)
include_directories(${EIGEN_INCLUDE_DIRS})
add_definitions(${EIGEN_DEFINITIONS})

find_package(yaml-cpp REQUIRED)
include_directories(${YAML_CPP_INCLUDE_DIR})

# see here: https://github.com/PointCloudLibrary/pcl/issues/3680
# when this is fixed, we can remove the following 3 lines.
if(NOT DEFINED CMAKE_SUPPRESS_DEVELOPER_WARNINGS)
    set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1 CACHE INTERNAL "No dev warnings")
endif()
find_package(PCL REQUIRED COMPONENTS common io)
include_directories(${PCL_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})

# Generate parameter files via rosparam_handler
generate_ros_parameter_files(cfg/Costmap2DROS.params
                             cfg/DWAPlanner.params
                             cfg/DWAPlannerROS.params
                             cfg/FeatureMap3D.params
                             cfg/FeatureMap3DROS.params
                             cfg/FullBodyPathVisualizerROS.params
                             cfg/FullBodyTrajectoryGenerator.params
                             cfg/FullBodyTrajectoryVisualizer.params
                             cfg/LatchedStopRotateController.params
                             cfg/LocalPlannerUtilROS.params
                             cfg/OdometryHelperROS.params
                             cfg/PATrajectoryPlanner.params
                             cfg/PATrajectoryPlannerROS.params
                             cfg/PanTilt.params
                             cfg/TrajectoryGenerator.params)

add_message_files(DIRECTORY msg
                  FILES Position2DInt.msg)
generate_messages(DEPENDENCIES std_msgs)

# catkin_package parameters: http://ros.org/doc/indigo/api/catkin/html/dev_guide/generated_cmake_api.html#catkin-package
catkin_package(DEPENDS Boost EIGEN PCL
               CATKIN_DEPENDS actionlib
                              angles
                              dynamic_reconfigure
                              geometry_msgs
                              grid_map_ros
                              message_runtime
                              nav_msgs
                              octomap_msgs
                              octomap_ros
                              pcl_conversions
                              pcl_ros
                              rmc_control_msgs
                              rmc_local_mapping
                              roscpp
                              rosparam_handler
                              sensor_msgs
                              std_msgs
                              trajectory_msgs
                              tf
                              tf2
                              tf2_geometry_msgs
                              tf2_ros
                              visualization_msgs
               INCLUDE_DIRS include
               LIBRARIES ${PROJECT_NAME}_core
                         ${PROJECT_NAME}_ros)

include_directories(include)

# The pure algorithmic part of the planner. It uses ROS message types and
# logging, but has no ROS runtime dependency (no node handles, publishers,
# subscribers or parameter server access).
add_library(${PROJECT_NAME}_core src/array_parser.cpp
                                 src/costmap_math.cpp
                                 src/costmap_model.cpp
                                 src/CoVisibilityFullBodyTrajectoryCostFunction.cpp
                                 src/DWAPlanner.cpp
                                 src/footprint.cpp
                                 src/footprint_helper.cpp
                                 src/FullBodyTrajectory.cpp
                                 src/FullBodyTrajectoryGenerator.cpp
                                 src/FullBodyTrajectorySearch.cpp
                                 src/goal_functions.cpp
                                 src/LocalPlannerUtil.cpp
                                 src/map_cell.cpp
                                 src/map_grid.cpp
                                 src/map_grid_cost_function.cpp
                                 src/obstacle_cost_function.cpp
                                 src/OdometryHelper.cpp
                                 src/oscillation_cost_function.cpp
                                 src/PATrajectoryPlanner.cpp
                                 src/POIFullBodyTrajectoryCostFunction.cpp
                                 src/RobotCentricIntensityOcTree.cpp
                                 src/simple_scored_sampling_planner.cpp
                                 src/simple_trajectory_generator.cpp
                                 src/tf2_helpers.cpp
                                 src/trajectory.cpp
                                 src/twirling_cost_function.cpp)

add_dependencies(${PROJECT_NAME}_core ${PROJECT_NAME}_gencfg
                                      ${PROJECT_NAME}_genparam
                                      ${PROJECT_NAME}_generate_messages_cpp
                                      ${catkin_EXPORTED_TARGETS})

target_link_libraries(${PROJECT_NAME}_core Threads::Threads
                                           ${catkin_LIBRARIES}
                                           ${Boost_LIBRARIES}
                                           ${Eigen_LIBRARIES}
                                           ${PCL_LIBRARIES})

# The ROS runtime layer: wrappers around the core classes that do the
# publishing, subscribing and parameter handling.
add_library(${PROJECT_NAME}_ros src/ros/DWAPlannerROS.cpp
                                src/ros/LatchedStopRotateControllerROS.cpp
                                src/ros/MapGridVisualizerROS.cpp
                                src/ros/PathSubscriber.cpp
                                src/ros/publisher_helpers.cpp
                                src/ros/tf2_ros_helpers.cpp)

add_dependencies(${PROJECT_NAME}_ros ${PROJECT_NAME}_gencfg
                                     ${PROJECT_NAME}_genparam
                                     ${PROJECT_NAME}_generate_messages_cpp
                                     ${catkin_EXPORTED_TARGETS})

target_link_libraries(${PROJECT_NAME}_ros Threads::Threads
                                          ${PROJECT_NAME}_core
                                          ${catkin_LIBRARIES}
                                          ${Boost_LIBRARIES})

add_executable(trajectory_planner nodes/trajectory_planner_action_server.cpp)
target_link_libraries(trajectory_planner
                                         Threads::Threads ${PROJECT_NAME}_ros
                                         ${PROJECT_NAME}_core
                                         ${catkin_LIBRARIES}
                                         ${Boost_LIBRARIES})

add_executable(occupancy_feature_map_3D nodes/occupancy_feature_map_3D_node.cpp)
target_link_libraries(occupancy_feature_map_3D
                                         Threads::Threads ${PROJECT_NAME}_ros
                                               ${PROJECT_NAME}_core
                                               ${catkin_LIBRARIES}
                                               ${Boost_LIBRARIES}
                                               ${PCL_LIBRARIES})

add_executable(pa_trajectory_planner nodes/pa_trajectory_planner_action_server.cpp)
target_link_libraries(pa_trajectory_planner
                                         Threads::Threads ${PROJECT_NAME}_ros
                                            ${PROJECT_NAME}_core
                                            ${catkin_LIBRARIES}
                                            ${Boost_LIBRARIES})

add_executable(full_body_path_visualizer nodes/full_body_path_visualizer_node.cpp)
target_link_libraries(full_body_path_visualizer
                                         Threads::Threads ${PROJECT_NAME}_ros
                                                ${PROJECT_NAME}_core
                                                ${catkin_LIBRARIES}
                                                ${Boost_LIBRARIES})

add_executable(nav_to_imu_publisher nodes/nav_to_imu_publisher.cpp)
target_link_libraries(nav_to_imu_publisher
                                         Threads::Threads ${PROJECT_NAME}_ros
                                           ${catkin_LIBRARIES}
                                           ${Boost_LIBRARIES})

install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})

install(TARGETS ${PROJECT_NAME}_core
                ${PROJECT_NAME}_ros
        DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})

install(TARGETS trajectory_planner
                occupancy_feature_map_3D
                pa_trajectory_planner
                full_body_path_visualizer
                nav_to_imu_publisher
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

if(CATKIN_ENABLE_TESTING)
    # Not a test: this executable regenerates the map/bag fixtures in test/data
    # that test_trajectory_planning consumes. The fixtures are committed, so it
    # is deliberately NOT registered with catkin_add_gtest (all registered
    # tests stay independent). Run it manually from the package root after
    # changing the fixture generation:
    #   cd <this package> && <devel>/lib/palp_trajectory_planning/helpers_test_write_data
    catkin_add_executable_with_gtest(helpers_test_write_data test/helpers_test_write_data.h test/helpers_test_write_data.cpp)
    target_include_directories(helpers_test_write_data PRIVATE test)
    target_link_libraries(helpers_test_write_data ${PROJECT_NAME}_ros
                                                  ${PROJECT_NAME}_core
                                                  ${catkin_LIBRARIES}
                                                  ${YAML_CPP_LIBRARIES}
                                                  ${PCL_LIBRARIES})

    catkin_add_gtest(test_trajectory_planning test/test_trajectory_planner.cpp
                                              test/ObstacleCostFunctionTest.cpp
                                              test/GoalCostFunctionTest.cpp
                                              test/PathCostFunctionTest.cpp
                                              test/DWAPlannerTest.cpp
                                              test/POIFullBodyTrajectoryCostFunctionTest.cpp
                                              test/FullBodyTrajectoryGeneratorTest.cpp
                                              test/FullBodyTrajectorySearchTest.cpp
                                              test/PATrajectoryPlannerTest.cpp
                                              test/PATrajectoryPlannerEtnaRegressionTest.cpp
                                              test/OccupancyFeatureMap3DTest.cpp
                                              test/CoVisibilityFullBodyTrajectoryCostFunctionTest.cpp
                                              test/PATrajectoryPlannerWithCoVisibilityCostTest.cpp
                                              test/PATrajectoryPlannerLShapedRegressionTest.cpp
                                              test/helpers_test_pa_trajectory_planner.cpp
                     WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}/)

    target_include_directories(test_trajectory_planning PRIVATE test)

    target_link_libraries(test_trajectory_planning ${PROJECT_NAME}_ros
                                                   ${PROJECT_NAME}_core
                                                   ${catkin_LIBRARIES}
                                                   ${YAML_CPP_LIBRARIES})
endif()
