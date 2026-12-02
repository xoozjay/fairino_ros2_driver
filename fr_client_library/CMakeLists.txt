cmake_minimum_required(VERSION 3.8)
project(fr_client_library)

find_package(ament_cmake REQUIRED)
find_package(CURL REQUIRED)

find_path(XMLRPC_C_INCLUDE_DIR NAMES xmlrpc-c/xml.hpp REQUIRED)
find_library(XMLRPC_CPP_LIB NAMES xmlrpc++ REQUIRED)
find_library(XMLRPC_C_LIB NAMES xmlrpc REQUIRED)
find_library(XMLRPC_XMLPARSE_LIB NAMES xmlrpc_xmlparse REQUIRED)
find_library(XMLRPC_XMLTOK_LIB NAMES xmlrpc_xmltok REQUIRED)
find_library(XMLRPC_UTIL_LIB NAMES xmlrpc_util REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/instant_channel.cpp
  src/robot_api.cpp
  src/software_version.cpp
  src/state_parser.cpp
  src/state_stream.cpp
  src/tcp_socket.cpp)
target_link_libraries(${PROJECT_NAME}
  PRIVATE
    CURL::libcurl
    ${XMLRPC_CPP_LIB}
    ${XMLRPC_C_LIB}
    ${XMLRPC_XMLPARSE_LIB}
    ${XMLRPC_XMLTOK_LIB}
    ${XMLRPC_UTIL_LIB})
target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  PRIVATE
    ${XMLRPC_C_INCLUDE_DIR})
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_executable(fr_probe src/fr_probe.cpp)
target_link_libraries(fr_probe ${PROJECT_NAME})
target_compile_options(fr_probe PRIVATE -Wall -Wextra -Wpedantic -Werror)
install(TARGETS fr_probe DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Threads REQUIRED)

  # Also exported (testing builds only) for the driver's tests: fr_client_library::fr_fake_controller
  add_library(fr_fake_controller STATIC test/fake_controller.cpp)
  target_include_directories(fr_fake_controller
    PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test>
      $<INSTALL_INTERFACE:include/${PROJECT_NAME}/testing>
    PRIVATE ${XMLRPC_C_INCLUDE_DIR})
  target_link_libraries(fr_fake_controller
    PUBLIC ${PROJECT_NAME} Threads::Threads
    PRIVATE
      ${XMLRPC_CPP_LIB}
      ${XMLRPC_C_LIB}
      ${XMLRPC_XMLPARSE_LIB}
      ${XMLRPC_XMLTOK_LIB}
      ${XMLRPC_UTIL_LIB})
  target_compile_features(fr_fake_controller PUBLIC cxx_std_17)
  target_compile_options(fr_fake_controller PRIVATE -Wall -Wextra -Wpedantic -Werror)
  install(FILES test/fake_controller.hpp DESTINATION include/${PROJECT_NAME}/testing)
  install(TARGETS fr_fake_controller EXPORT export_${PROJECT_NAME} ARCHIVE DESTINATION lib)

  ament_add_gtest(test_version_and_model test/test_version_and_model.cpp)
  target_link_libraries(test_version_and_model ${PROJECT_NAME})
  target_compile_options(test_version_and_model PRIVATE -Wall -Wextra -Wpedantic -Werror)

  foreach(t state_stream robot_api instant_channel)
    ament_add_gtest(test_${t} test/test_${t}.cpp)
    target_link_libraries(test_${t} fr_fake_controller)
    target_compile_options(test_${t} PRIVATE -Wall -Wextra -Wpedantic -Werror)
  endforeach()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
