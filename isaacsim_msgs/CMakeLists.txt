cmake_minimum_required(VERSION 3.8)
project(isaacsim_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/ArticulatedLink.msg
  msg/Ceiling.msg
  msg/ContactSensor.msg
  msg/Door.msg
  msg/Elevator.msg
  msg/Floor.msg
  msg/JointCommand.msg
  msg/JointDynamics.msg
  msg/JointReading.msg
  msg/Light.msg
  msg/LightState.msg
  msg/Material.msg
  msg/PhysicsParams.msg
  msg/Prim.msg
  msg/Scale.msg
  msg/Wall.msg
  srv/DeleteLights.srv
  srv/DeletePrims.srv
  srv/DriveArticulated.srv
  srv/EditPrims.srv
  srv/GetPrims.srv
  srv/ResetWorld.srv
  srv/SetLights.srv
  srv/SetLoopRates.srv
  srv/SetMapOffset.srv
  srv/SpawnArticulated.srv
  srv/SpawnCeilings.srv
  srv/SpawnFloors.srv
  srv/SpawnLights.srv
  srv/SpawnPrims.srv
  srv/SpawnUrdf.srv
  srv/SpawnWalls.srv
  srv/StepSimulation.srv
  srv/WeldPrim.srv
  DEPENDENCIES std_msgs geometry_msgs
)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
