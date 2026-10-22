include_directories(${CMAKE_CURRENT_SOURCE_DIR}/time)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/log)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/config)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/mempool)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/barrier)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/actor)

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/threadPool)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/barrier)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/alg
)
add_library(UTIL STATIC log/log.c time/time_stat.c config/config.c mempool/mempool.c build_info.c)
target_link_libraries(UTIL PRIVATE cjson)
target_link_libraries(UTIL PUBLIC thread-pool barrier alg)