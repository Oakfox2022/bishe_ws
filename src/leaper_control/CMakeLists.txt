cmake_minimum_required(VERSION 3.8)
project(leaper_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_definitions(-DCMAKE_CURRENT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${TORCH_CXX_FLAGS}")

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcpputils REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)

# UART
find_package(PkgConfig)
pkg_search_module(SERIAL REQUIRED libserial)
include_directories(${SERIAL_INCLUDE_DIRS})
link_directories(${SERIAL_LIBRARY_DIRS})

# matplotlibcpp
find_package(Python3 COMPONENTS Development NumPy REQUIRED)# 寻找 Python3
include_directories(${Python3_INCLUDE_DIRS})# 设置 Python3 头文件和库路径
link_directories(${Python3_LIBRARY_DIRS})
add_definitions(-DPYTHON_EXECUTABLE=${Python3_EXECUTABLE})

# osqp
include_directories(include /usr/include/eigen3)
include_directories(/usr/local/include/osqp /usr/local/include/OsqpEigen)
link_libraries(OsqpEigen osqp pthread)
add_definitions(-DOSQP_EIGEN_OSQP_IS_V1 -DEIGEN_STACK_ALLOCATION_LIMIT=0)

# Pytorch
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_PREFIX_PATH "/opt/libtorch")  # 指向libtorch目录
set(Torch_DIR "/opt/libtorch/share/cmake/Torch")
find_package(Torch REQUIRED)
include_directories(
    ${TORCH_INCLUDE_DIRS}
    /opt/libtorch/include  
    /opt/libtorch/include/torch/csrc/api/include       
)

# Make sure to find correct Python version based on ROS distro
if(DEFINED ENV{ROS_DISTRO})
    set(ROS_DISTRO_ENV $ENV{ROS_DISTRO})
    if(ROS_DISTRO_ENV STREQUAL "foxy")
      find_package(Python3 3.8 EXACT COMPONENTS Interpreter Development REQUIRED)
    elseif(ROS_DISTRO_ENV STREQUAL "humble")
      find_package(Python3 3.10 EXACT COMPONENTS Interpreter Development REQUIRED)
    else()
      # Not very sure what would the default case be. A fuzzy match?
      find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
    endif()
endif()

add_library(observation src/rl/obser.cpp)
target_link_libraries(observation "${TORCH_LIBRARIES}")
set_property(TARGET observation PROPERTY CXX_STANDARD 17)

add_library(rl_sdk src/rl/rl.cpp)
target_link_libraries(rl_sdk "${TORCH_LIBRARIES}" Python3::Python Python3::Module)
set_property(TARGET rl_sdk PROPERTY CXX_STANDARD 17)
find_package(Python3 COMPONENTS NumPy)
if(Python3_NumPy_FOUND)
  target_link_libraries(rl_sdk Python3::NumPy)
else()
  target_compile_definitions(rl_sdk WITHOUT_NUMPY)
endif()

# ========================================== [controller] =================================================
file(GLOB_RECURSE SRC_LIST
    "src/*/*.cpp"
    "src/*/*.cc"
)
add_executable(controller src/controller.cpp ${SRC_LIST})
target_include_directories(controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(controller PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(controller rclcpp rcpputils realtime_tools std_msgs kdl_parser sensor_msgs tf2 tf2_ros geometry_msgs nav_msgs)
target_link_libraries(controller ${SERIAL_LIBRARIES} ${TORCH_LIBRARIES} observation rl_sdk yaml-cpp Python3::Python osqp OsqpEigen)
target_precompile_headers(controller PRIVATE <eigen3/Eigen/Dense> <eigen3/Eigen/Sparse>)
# # ========================================== [running] =================================================
add_executable(running unit/running.cpp)
target_include_directories(running PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(running PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(running rclcpp sensor_msgs)
target_link_libraries(running ${SERIAL_LIBRARIES})

# # ========================================== [imu] =================================================
add_executable(imu unit/imu.cpp)
target_include_directories(imu PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(imu PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(imu rclcpp sensor_msgs tf2)
target_link_libraries(imu ${SERIAL_LIBRARIES} Python3::Python)

# # ========================================== [links] =================================================
add_executable(links unit/links.cpp)
target_include_directories(links PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(links PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(links rclcpp tf2 tf2_ros geometry_msgs)
target_link_libraries(links ${SERIAL_LIBRARIES})

# # ========================================== [feedback] =================================================
add_executable(feedback unit/feedback.cpp)
target_include_directories(feedback PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(feedback PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(feedback rclcpp sensor_msgs)
target_link_libraries(feedback ${SERIAL_LIBRARIES})

# # ========================================== [boot] =================================================
add_executable(boot boot/boot.cpp)
target_include_directories(boot PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(boot PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(boot rclcpp)
target_link_libraries(boot ${SERIAL_LIBRARIES})

# # ========================================== [keyboardcontrol] =================================================
add_executable(keyboardcontrol src/keyboardcontrol.cpp)

target_include_directories(keyboardcontrol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_compile_features(keyboardcontrol PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

ament_target_dependencies(
  keyboardcontrol
  "rclcpp"
  "std_msgs"
)


# ========================================== [install] =================================================
install(TARGETS 
controller 
running 
imu 
links 
feedback 
boot 
keyboardcontrol 
DESTINATION lib/${PROJECT_NAME})

# install(TARGETS DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}/)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()