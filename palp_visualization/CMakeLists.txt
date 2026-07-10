cmake_minimum_required(VERSION 3.0.2)
project(palp_visualization)

find_package(catkin REQUIRED COMPONENTS rospy)

catkin_python_setup()

catkin_package(CATKIN_DEPENDS rospy)

if(CATKIN_ENABLE_TESTING)
    # The visualize_* tests read the bagfiles and cost maps that the
    # palp_trajectory_planning tests write to its test/data/output directory
    # and save their plots to test/data/output/visualization there. The
    # working directory therefore points into the sibling package. Run the
    # palp_trajectory_planning tests first — test stages of different packages
    # are NOT ordered by the package dependency, so invoke them sequentially:
    # `catkin test palp_trajectory_planning && catkin test --no-deps palp_visualization`
    # (or the two run_tests_* targets one after the other with catkin_make).
    set(DATA_WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../palp_trajectory_planning)

    catkin_add_nosetests(test/rmc_tf2_helpers_test.py)
    catkin_add_nosetests(test/visualize_etna_test.py WORKING_DIRECTORY ${DATA_WORKING_DIRECTORY})
    catkin_add_nosetests(test/visualize_goal_cost_function_test.py WORKING_DIRECTORY ${DATA_WORKING_DIRECTORY})
    catkin_add_nosetests(test/visualize_dwa_planner_test.py WORKING_DIRECTORY ${DATA_WORKING_DIRECTORY})
    catkin_add_nosetests(test/visualize_POI_cost_function_test.py WORKING_DIRECTORY ${DATA_WORKING_DIRECTORY})
    catkin_add_nosetests(test/visualize_full_body_trajectory_generator_test.py WORKING_DIRECTORY ${DATA_WORKING_DIRECTORY})
    catkin_add_nosetests(test/visualize_full_body_trajectory_search_test.py WORKING_DIRECTORY ${DATA_WORKING_DIRECTORY})
    catkin_add_nosetests(test/visualize_pa_trajectory_planner_test.py WORKING_DIRECTORY ${DATA_WORKING_DIRECTORY})
    catkin_add_nosetests(test/visualize_pa_trajectory_planner_etna_regression_test.py WORKING_DIRECTORY ${DATA_WORKING_DIRECTORY})
    catkin_add_nosetests(test/visualize_occupancy_feature_map_3D_test.py WORKING_DIRECTORY ${DATA_WORKING_DIRECTORY})
    catkin_add_nosetests(test/visualize_co_visibility_cost_function_test.py WORKING_DIRECTORY ${DATA_WORKING_DIRECTORY})
    catkin_add_nosetests(test/visualize_pa_trajectory_planner_with_co_visibility_cost_test.py WORKING_DIRECTORY ${DATA_WORKING_DIRECTORY})
    catkin_add_nosetests(test/visualize_pa_trajectory_planner_L_shaped_regression_test.py WORKING_DIRECTORY ${DATA_WORKING_DIRECTORY})
endif()
