cmake_minimum_required(VERSION 3.8)
project(avrcr_cpp_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)#其中 -Wextra 就会检查未使用的参数。声明没调用的函数就会有警告
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED) #xhx for odom
find_package(tf2 REQUIRED) #xhx for odom
find_package(tf2_ros REQUIRED)         # for TransformBroadcaster
find_package(geometry_msgs REQUIRED)   # for Twist, TransformStamped
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

# Add user sources
add_subdirectory(src/User)

# 自动收集 src 目录下所有 .cpp 文件
#GLOB：只搜索当前目录。
#GLOB_RECURSE：递归搜索当前目录及所有子目录。
#file(GLOB_RECURSE SOURCES "src/*.cpp")
file(GLOB SOURCES "src/*.cpp")
# 为每个 .cpp 文件创建可执行文件
foreach(source_file ${SOURCES})
  get_filename_component(target_name ${source_file} NAME_WE)
  add_executable(${target_name} ${source_file})
  ament_target_dependencies(${target_name} 
    rclcpp sensor_msgs nav_msgs tf2 tf2_ros geometry_msgs)
  target_include_directories(${target_name} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
  target_compile_features(${target_name} PUBLIC c_std_99 cxx_std_17)

  # 关键：链接 User/cpp 库
  target_link_libraries(${target_name} ${USER_LIB_NAME})

  install(TARGETS ${target_name} DESTINATION lib/${PROJECT_NAME})
endforeach()


install(DIRECTORY launch/
        DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY urdf/
        DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY config/
        DESTINATION share/${PROJECT_NAME}/config)
#install(DIRECTORY launch/ urdf/ config/
#        DESTINATION share/${PROJECT_NAME})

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