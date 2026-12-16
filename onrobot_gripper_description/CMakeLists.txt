cmake_minimum_required(VERSION 3.16)
project(onrobot_gripper_description)

option(ONROBOT_PROFILES_STANDALONE "Build the offline profile library/CLI without ROS" OFF)
if(NOT ONROBOT_PROFILES_STANDALONE)
  find_package(ament_cmake REQUIRED)
  find_package(ament_cmake_python REQUIRED)
  find_package(yaml_cpp_vendor REQUIRED)
endif()
find_package(OpenSSL REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME}_profiles SHARED
  src/gripper_profile.cpp src/tool_configuration.cpp src/three_finger_geometry.cpp)
target_compile_features(${PROJECT_NAME}_profiles PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_profiles PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_profiles PUBLIC yaml-cpp::yaml-cpp OpenSSL::Crypto)
set_target_properties(${PROJECT_NAME}_profiles PROPERTIES
  OUTPUT_NAME onrobot_gripper_profiles)

add_executable(resolve_gripper_profile src/resolve_gripper_profile.cpp)
target_compile_features(resolve_gripper_profile PRIVATE cxx_std_17)
target_link_libraries(resolve_gripper_profile PRIVATE ${PROJECT_NAME}_profiles)
add_executable(resolve_tool_configuration src/resolve_tool_configuration.cpp)
target_link_libraries(resolve_tool_configuration PRIVATE ${PROJECT_NAME}_profiles)
set_target_properties(resolve_gripper_profile resolve_tool_configuration PROPERTIES
  INSTALL_RPATH "$ORIGIN/../lib")

install(TARGETS ${PROJECT_NAME}_profiles
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS resolve_gripper_profile resolve_tool_configuration RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)
if(NOT ONROBOT_PROFILES_STANDALONE)
  ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
  ament_export_dependencies(OpenSSL yaml-cpp)
else()
  include(CMakePackageConfigHelpers)
  configure_package_config_file(cmake/onrobot_gripper_profilesConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/onrobot_gripper_profilesConfig.cmake"
    INSTALL_DESTINATION lib/cmake/onrobot_gripper_profiles)
  install(EXPORT export_${PROJECT_NAME} NAMESPACE onrobot::
    DESTINATION lib/cmake/onrobot_gripper_profiles)
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/onrobot_gripper_profilesConfig.cmake"
    DESTINATION lib/cmake/onrobot_gripper_profiles)
endif()

install(DIRECTORY config doc urdf meshes DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)
install(DIRECTORY examples DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
if(NOT ONROBOT_PROFILES_STANDALONE)
  ament_python_install_package(${PROJECT_NAME})
endif()
# Own preset resources in this package: isolated colcon prefixes cannot resolve
# relative paths into a sibling package prefix. Do not install another package's
# paths, which would create conflicting ownership in a merged/debian install.
install(FILES
    ../onrobot_2fg7/meshes/base_link.dae
    ../onrobot_2fg7/meshes/base_link_low.dae
    ../onrobot_2fg7/meshes/base_link.STL
    ../onrobot_2fg7/meshes/finger_base_link.STL
    ../onrobot_2fg7/meshes/silicone_fingertip_link.dae
    ../onrobot_2fg7/meshes/silicone_fingertip_link.STL
    ../onrobot_2fg7/meshes/aluminum_fingertip_link.dae
    ../onrobot_2fg7/meshes/aluminum_fingertip_link.STL
    DESTINATION share/${PROJECT_NAME}/config/resources/2fg7)
install(FILES
    ../onrobot_2fg14/meshes/base_link.dae
    ../onrobot_2fg14/meshes/base_link.STL
    ../onrobot_2fg14/meshes/finger_base_link.STL
    ../onrobot_2fg14/meshes/fingertip_link.dae
    ../onrobot_2fg14/meshes/fingertip_link.STL
    DESTINATION share/${PROJECT_NAME}/config/resources/2fg14)
foreach(model rg2 rg6)
  foreach(tip x 50_standard 50_x 100_standard 100_x)
    install(FILES ../onrobot_${model}/meshes/fingertip_${tip}_link.dae
                  ../onrobot_${model}/meshes/fingertip_${tip}_link.STL
      DESTINATION share/${PROJECT_NAME}/config/resources/${model})
  endforeach()
endforeach()
file(GLOB configuration_presets CONFIGURE_DEPENDS "config/tool_configurations/*.yaml")
foreach(preset_path IN LISTS configuration_presets)
    get_filename_component(preset_name "${preset_path}" NAME)
    file(READ "${preset_path}" preset)
    foreach(model 2fg7 2fg14 rg2 rg6)
    string(REPLACE "../../../onrobot_${model}/meshes/"
      "../resources/${model}/" preset "${preset}")
    endforeach()
    file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/${preset_name}" "${preset}")
    install(FILES "${CMAKE_CURRENT_BINARY_DIR}/${preset_name}"
      DESTINATION share/${PROJECT_NAME}/config/tool_configurations)
endforeach()

set(onrobot_internal_tests "${CMAKE_CURRENT_SOURCE_DIR}/../internal/${PROJECT_NAME}/tests.cmake")
if(BUILD_TESTING AND NOT ONROBOT_PROFILES_STANDALONE AND EXISTS "${onrobot_internal_tests}")
  include("${onrobot_internal_tests}")
endif()

if(NOT ONROBOT_PROFILES_STANDALONE)
  ament_package()
endif()
