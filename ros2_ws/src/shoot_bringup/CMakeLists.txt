cmake_minimum_required(VERSION 3.8)
project(shoot_bringup)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

get_filename_component(SHOOT_WS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." REALPATH)
set(SHOOT_MAP_PGM "${SHOOT_WS_ROOT}/src/robot_slam/maps/shoot.pgm")
set(SHOOT_MAP_YAML "${SHOOT_WS_ROOT}/src/robot_slam/maps/shoot.yaml")
if(NOT EXISTS "${SHOOT_MAP_PGM}" OR NOT EXISTS "${SHOOT_MAP_YAML}")
  message(FATAL_ERROR "The source shoot map is required to build the Jazzy simulation")
endif()

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${SHOOT_MAP_PGM}" "${SHOOT_MAP_YAML}"
  "${CMAKE_CURRENT_SOURCE_DIR}/scripts/map_to_gz_world.py"
  "${CMAKE_CURRENT_SOURCE_DIR}/scripts/map_io.py")
set(GENERATED_WORLDS)
foreach(RENDER_ENGINE ogre ogre2)
  set(GENERATED_WORLD "${CMAKE_CURRENT_BINARY_DIR}/shoot_world_${RENDER_ENGINE}.sdf")
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/map_to_gz_world.py"
            --map "${SHOOT_MAP_PGM}" --yaml "${SHOOT_MAP_YAML}"
            --render-engine "${RENDER_ENGINE}" --output "${GENERATED_WORLD}"
    RESULT_VARIABLE WORLD_GENERATION_RESULT
    OUTPUT_VARIABLE WORLD_GENERATION_STDOUT
    ERROR_VARIABLE WORLD_GENERATION_STDERR
  )
  if(NOT WORLD_GENERATION_RESULT EQUAL 0)
    message(FATAL_ERROR "Gazebo ${RENDER_ENGINE} world generation failed:\n${WORLD_GENERATION_STDOUT}\n${WORLD_GENERATION_STDERR}")
  endif()
  list(APPEND GENERATED_WORLDS "${GENERATED_WORLD}")
endforeach()

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(FILES maps/shoot.yaml DESTINATION share/${PROJECT_NAME}/maps)
install(FILES "${SHOOT_MAP_PGM}" DESTINATION share/${PROJECT_NAME}/maps RENAME shoot.pgm)
install(FILES ${GENERATED_WORLDS} DESTINATION share/${PROJECT_NAME}/worlds)
install(PROGRAMS scripts/shoot_sim.py scripts/map_scan.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/map_io.py DESTINATION lib/${PROJECT_NAME})

ament_package()
