add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/threadPool)
add_library(UTIL STATIC log.c time_stat.c config.c)
target_link_libraries(UTIL PRIVATE cjson)
target_link_libraries(UTIL PUBLIC thread-pool)