cmake_minimum_required(VERSION 3.16)
project(tesseract_planning_conversions)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(tesseract REQUIRED COMPONENTS common collision)
find_package(tesseract_planning REQUIRED COMPONENTS command_language motion_planners_trajopt)
find_package(tesseract_planning_instruction_msgs REQUIRED)
find_package(tesseract_planning_profile_msgs REQUIRED)
find_package(trajopt_common REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/instruction_conversions.cpp
  src/profile_conversions.cpp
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
  tesseract::motion_planners_trajopt
  trajopt::trajopt_common
)

ament_target_dependencies(${PROJECT_NAME}
  tesseract_planning_instruction_msgs
  tesseract_planning_profile_msgs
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

  ament_add_gtest(test_profile_dictionary_conversions
    test/test_profile_dictionary_conversions.cpp
  )
  target_link_libraries(test_profile_dictionary_conversions ${PROJECT_NAME})

  ament_add_gtest(test_instruction_conversions
    test/test_instruction_conversions.cpp
  )
  target_link_libraries(test_instruction_conversions ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  tesseract
  tesseract_planning
  tesseract_planning_instruction_msgs
  tesseract_planning_profile_msgs
  trajopt_common
)

ament_package()
