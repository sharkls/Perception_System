cmake_minimum_required(VERSION 3.16)

project(fastddsser)

file(GLOB_RECURSE FASTDDS_SRC_FILES 
  data/*.cxx
)

add_library(${PROJECT_NAME} SHARED ${FASTDDS_SRC_FILES})

file(GLOB FASTDDS_SYNC_SRC_FILES
  data_sync/CSyncSensorFrameData*.cxx
)

if(FASTDDS_SYNC_SRC_FILES)
  add_library(${PROJECT_NAME}_sync SHARED ${FASTDDS_SYNC_SRC_FILES})
endif()

set_target_properties(${PROJECT_NAME} PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
)

target_include_directories(${PROJECT_NAME} PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/data
  ${NS_THIRDPARTY_ROOT}/fastdds/include
  ${NS_THIRDPARTY_ROOT}/tinyxml2/include
)

target_link_directories(${PROJECT_NAME} PUBLIC
  ${NS_THIRDPARTY_ROOT}/fastdds/lib/${NS_PLATFORM_LIB_DIR}
  ${NS_THIRDPARTY_ROOT}/tinyxml2/lib/${NS_PLATFORM_LIB_DIR}
  ${NS_THIRDPARTY_ROOT}/foonathan/lib/${NS_PLATFORM_LIB_DIR}
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  fastcdr
  fastrtps
  tinyxml2
)

if(TARGET ${PROJECT_NAME}_sync)
  set_target_properties(${PROJECT_NAME}_sync PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
  )

  target_include_directories(${PROJECT_NAME}_sync PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/data_sync
    ${CMAKE_CURRENT_SOURCE_DIR}/data
    ${NS_THIRDPARTY_ROOT}/fastdds/include
    ${NS_THIRDPARTY_ROOT}/tinyxml2/include
  )

  target_link_directories(${PROJECT_NAME}_sync PUBLIC
    ${NS_THIRDPARTY_ROOT}/fastdds/lib/${NS_PLATFORM_LIB_DIR}
    ${NS_THIRDPARTY_ROOT}/tinyxml2/lib/${NS_PLATFORM_LIB_DIR}
    ${NS_THIRDPARTY_ROOT}/foonathan/lib/${NS_PLATFORM_LIB_DIR}
  )

  target_link_libraries(${PROJECT_NAME}_sync PUBLIC
    ${PROJECT_NAME}
    fastcdr
    fastrtps
    tinyxml2
  )
endif()
