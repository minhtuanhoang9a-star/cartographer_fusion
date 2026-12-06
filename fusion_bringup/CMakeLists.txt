cmake_minimum_required(VERSION 3.16)
project(fusion_bringup VERSION 0.1.0)

find_package(ament_cmake REQUIRED)

# Launch files, URDF/xacro and experiment profiles are data only.
install(DIRECTORY
  config
  launch
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

# Optional RViz preset (created by a later module).
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/rviz")
  install(DIRECTORY rviz
    DESTINATION share/${PROJECT_NAME}
  )
endif()

# Benchmark/validation helpers are executable tools, not shared data.
file(GLOB FUSION_BRINGUP_SCRIPTS CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/scripts/*.py"
  "${CMAKE_CURRENT_SOURCE_DIR}/scripts/*.sh"
)
if(FUSION_BRINGUP_SCRIPTS)
  install(PROGRAMS ${FUSION_BRINGUP_SCRIPTS}
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

ament_package()
