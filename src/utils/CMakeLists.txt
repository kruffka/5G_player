add_library(UTIL STATIC log.c time_stat.c config.c)
target_link_libraries(UTIL PRIVATE cjson)