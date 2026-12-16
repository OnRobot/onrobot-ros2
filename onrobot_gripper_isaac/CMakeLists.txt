cmake_minimum_required(VERSION 3.16)
project(onrobot_gripper_isaac)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(ONROBOT_ISAAC_ASSET_REPOSITORY "" CACHE PATH
  "Directory containing a compatible non-ROS onrobot-isaacsim repository")
set(asset_path_args --package-root "${CMAKE_CURRENT_SOURCE_DIR}")
if(ONROBOT_ISAAC_ASSET_REPOSITORY)
  list(APPEND asset_path_args --asset-repository "${ONROBOT_ISAAC_ASSET_REPOSITORY}")
endif()
execute_process(
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/isaac_model_contract.py"
    ${asset_path_args}
  RESULT_VARIABLE asset_path_result OUTPUT_VARIABLE asset_repository
  OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_VARIABLE asset_path_error)
if(NOT asset_path_result EQUAL 0)
  message(FATAL_ERROR "${asset_path_error}")
endif()
execute_process(
  COMMAND "${Python3_EXECUTABLE}" "${asset_repository}/tools/validate_assets.py"
    --manifest-only --root "${asset_repository}"
  RESULT_VARIABLE asset_check_result ERROR_VARIABLE asset_check_error)
if(NOT asset_check_result EQUAL 0)
  message(FATAL_ERROR "Isaac asset integrity check failed: ${asset_check_error}")
endif()
install(DIRECTORY "${asset_repository}/assets" DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)
install(FILES "${asset_repository}/asset_manifest.json" DESTINATION share/${PROJECT_NAME})

install(
  DIRECTORY config doc resource
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(
  PROGRAMS
    scripts/author_2fg14_asset.py
    scripts/author_rg6_asset.py
    scripts/run_articulation_test.py
    scripts/run_hardware_in_loop.py
    scripts/run_ros_bridge.py
    scripts/run_conventional_ros_bridge.py
    scripts/run_rg2ft_ros_bridge.py
    scripts/run_three_finger_ros_bridge.py
    scripts/run_hex_wrench_demo.py
    scripts/run_kinematic_qualification.py
    scripts/run_drive_step_response.py
    scripts/run_2fg_dynamic_contact_test.py
    scripts/run_physical_motion_showcase.py
    scripts/run_workpiece_showcase.py
    scripts/run_physical_motion_showcase_matrix.py
    scripts/run_payload_retention_matrix.py
    scripts/run_payload_retention_test.py
    scripts/run_synthetic_grip_learning.py
    scripts/run_rg2_tip_contact_test.py
    scripts/validate_asset_contract.py
    scripts/validate_physical_motion_results.py
    scripts/validate_payload_retention_results.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES
    scripts/asset_visual_materials.py
    scripts/isaac_model_contract.py
    scripts/three_finger_sim_session.py
    scripts/conventional_sim_session.py
    scripts/bridge_watchdog_diagnostics.py
    scripts/rg2ft_sim_coordinates.py
    scripts/rg2ft_sim_sensors.py
    scripts/rg2ft_sim_imu.py
    scripts/rg2ft_sim_telemetry.py
    scripts/rg2ft_isaac_adapter.py
    scripts/grip_drive_control.py
    scripts/isaac_runtime_compat.py
    scripts/showcase_branding.py
    scripts/synthetic_grip_learning.py
  DESTINATION lib/${PROJECT_NAME}
)

# The evaluation runner uses the same maintained controller as the standalone
# asset repository. Keep its source there instead of maintaining a second copy.
set(three_finger_tools
  three_finger_motion.py isaac_three_finger_controller.py preview_lighting.py)
set(three_finger_tools_available TRUE)
foreach(tool IN LISTS three_finger_tools)
  if(NOT EXISTS "${asset_repository}/tools/${tool}")
    set(three_finger_tools_available FALSE)
  endif()
endforeach()
if(three_finger_tools_available)
  foreach(tool IN LISTS three_finger_tools)
    install(FILES "${asset_repository}/tools/${tool}" DESTINATION lib/${PROJECT_NAME})
  endforeach()
else()
  message(STATUS "3FG Isaac Move controller unavailable in this asset release; parallel models remain available")
endif()

# Reuse the accepted non-ROS controller and its canonical scene helpers.
set(conventional_tools isaac_gripper_runtime.py isaac_two_finger_controller.py
  two_finger_controller.py two_finger_configuration.py two_finger_scene.py preview_lighting.py)
set(conventional_tools_available TRUE)
install(FILES "${asset_repository}/tools/quick_changer.py"
  DESTINATION share/${PROJECT_NAME}/tools OPTIONAL)
foreach(tool IN LISTS conventional_tools)
  if(NOT EXISTS "${asset_repository}/tools/${tool}")
    set(conventional_tools_available FALSE)
  endif()
endforeach()
if(conventional_tools_available)
  foreach(tool IN LISTS conventional_tools)
    install(FILES "${asset_repository}/tools/${tool}" DESTINATION share/${PROJECT_NAME}/tools)
  endforeach()
else()
  message(STATUS "Conventional two-finger controller unavailable in this asset release; joint-drive control remains available")
endif()

# Preserve the standalone controller's relative asset/tool layout.
if(EXISTS "${asset_repository}/tools/rg2_ft/exts/onrobot.rg2ft.panel/rg2ft_panel/runtime.py")
  install(DIRECTORY "${asset_repository}/tools/rg2_ft" DESTINATION share/${PROJECT_NAME}/tools
    PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
endif()

# The standalone HEX example owns its scene and has no ROS dependency.
if(EXISTS "${asset_repository}/tools/show_hex_wrench.py" AND
   EXISTS "${asset_repository}/tools/hex_wrench.py")
  install(FILES "${asset_repository}/tools/show_hex_wrench.py"
                "${asset_repository}/tools/hex_wrench.py"
                "${asset_repository}/tools/preview_lighting.py" DESTINATION share/${PROJECT_NAME}/tools)
endif()

# RG tools are optional independently of the 2FG helper closure.
set(rg_conventional_tools isaac_gripper_runtime.py isaac_rg_controller.py
  rg_controller.py rg_scene.py preview_lighting.py)
set(rg_conventional_tools_available TRUE)
foreach(tool IN LISTS rg_conventional_tools)
  if(NOT EXISTS "${asset_repository}/tools/${tool}")
    set(rg_conventional_tools_available FALSE)
  endif()
endforeach()
if(rg_conventional_tools_available)
  install(FILES "${asset_repository}/tools/rg_configuration.py"
    DESTINATION share/${PROJECT_NAME}/tools OPTIONAL)
  foreach(tool IN LISTS rg_conventional_tools)
    install(FILES "${asset_repository}/tools/${tool}" DESTINATION share/${PROJECT_NAME}/tools)
  endforeach()
else()
  message(STATUS "Conventional RG controller unavailable in this asset release; joint-drive control remains available")
endif()

install(
  FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

set(onrobot_internal_tests "${CMAKE_CURRENT_SOURCE_DIR}/../internal/${PROJECT_NAME}/tests.cmake")
if(BUILD_TESTING AND EXISTS "${onrobot_internal_tests}")
  include("${onrobot_internal_tests}")
endif()

ament_package()
