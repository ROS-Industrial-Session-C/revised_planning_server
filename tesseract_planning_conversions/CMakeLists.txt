cmake_minimum_required(VERSION 3.16)
project(tesseract_planning_conversions)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tesseract REQUIRED COMPONENTS common collision)
find_package(tesseract_planning REQUIRED COMPONENTS command_language motion_planners_simple motion_planners_trajopt motion_planners_trajopt_ifopt motion_planners_ompl motion_planners_descartes task_composer task_composer_planning time_parameterization_isp)
find_package(tesseract_planning_instruction_msgs REQUIRED)
find_package(tesseract_planning_profile_msgs REQUIRED)
find_package(tesseract_rosutils REQUIRED)
find_package(trajopt_common REQUIRED)
find_package(tesseract_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/instruction_conversions.cpp
  src/pipeline_profile_conversions.cpp
  src/profile_conversions.cpp
  src/trajectory_conversions.cpp
)
target_compile_definitions(${PROJECT_NAME}
  PRIVATE TESSERACT_PLANNING_CONVERSIONS_BUILDING_LIBRARY
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)

target_link_libraries(${PROJECT_NAME}
  tesseract::common
  tesseract::collision
  tesseract::command_language
  tesseract::motion_planners_simple
  tesseract::motion_planners_trajopt
  tesseract::motion_planners_trajopt_ifopt
  tesseract::motion_planners_ompl
  tesseract::motion_planners_descartes
  tesseract::task_composer_planning_nodes
  tesseract::time_parameterization_isp
  tesseract_rosutils::tesseract_rosutils
  trajopt::trajopt_common
)

ament_target_dependencies(${PROJECT_NAME}
  tesseract_msgs
  tesseract_planning_instruction_msgs
  tesseract_planning_profile_msgs
  trajectory_msgs
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)



add_executable(instruction_conversion_service
        src/instruction_conversion_service.cpp
        src/cpp_ros_conversion.cpp)
target_link_libraries(instruction_conversion_service
        PUBLIC
        rclcpp::rclcpp

        ${PROJECT_NAME}

        tesseract::command_language
        tesseract::common
        ${trajectory_msgs_TARGETS} # TODO need to discuss this
        ${tesseract_msgs_TARGETS} # TODO need to discuss this

        ${tesseract_planning_instruction_msgs_TARGETS}
#        ${tesseract_planning_profile_msgs_TARGETS}
        tesseract_rosutils::tesseract_rosutils
        PRIVATE
)
target_include_directories(instruction_conversion_service PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:include>"
)
install(TARGETS instruction_conversion_service
        DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_collision_conversions
    test/test_collision_conversions.cpp
  )
  target_link_libraries(test_collision_conversions ${PROJECT_NAME})

  ament_add_gtest(test_profile_conversions
    test/test_profile_conversions.cpp
  )
  target_link_libraries(test_profile_conversions ${PROJECT_NAME})

  ament_add_gtest(test_pipeline_profile_conversions
    test/test_pipeline_profile_conversions.cpp
  )
  target_link_libraries(test_pipeline_profile_conversions ${PROJECT_NAME} rclcpp::rclcpp)

  ament_add_gtest(test_profile_dictionary_conversions
    test/test_profile_dictionary_conversions.cpp
  )
  target_link_libraries(test_profile_dictionary_conversions ${PROJECT_NAME})

  ament_add_gtest(test_instruction_conversions
    test/test_instruction_conversions.cpp
  )
  target_link_libraries(test_instruction_conversions ${PROJECT_NAME})

  ament_add_gtest(test_trajectory_conversions
    test/test_trajectory_conversions.cpp
  )
  target_link_libraries(test_trajectory_conversions ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  tesseract
  tesseract_planning
  tesseract_planning_instruction_msgs
  tesseract_planning_profile_msgs
  tesseract_rosutils
  tesseract_msgs
  trajopt_common
  trajectory_msgs
)

ament_package()
