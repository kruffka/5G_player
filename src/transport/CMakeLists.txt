# ZMQ-транспорт gNB<->UE (шаг 0-1 плана ).
# Заголовки libzmq 4.3.4 лежат в third-party/zmq (pinned), линкуемся на
# системный libzmq.so.5 (dev-пакет в контейнере недоступен, sudo запрещён).

find_path(ZMQ_INCLUDE_DIR zmq.h HINTS ${APP_DIR}/third-party/zmq)
find_file(ZMQ_LIBRARY libzmq.so.5 PATHS /usr/lib/x86_64-linux-gnu /usr/lib /usr/local/lib)

add_library(transport STATIC transport.c link_hal.c exchange.c)
target_link_libraries(transport PUBLIC radio_usrp)

if (ZMQ_INCLUDE_DIR AND ZMQ_LIBRARY)
    target_include_directories(transport PUBLIC ${ZMQ_INCLUDE_DIR})
    target_link_libraries(transport PUBLIC ${ZMQ_LIBRARY} pthread)
    target_compile_definitions(transport PUBLIC HAVE_ZMQ=1)
    message(STATUS "transport: ZMQ enabled (${ZMQ_LIBRARY})")
else()
    target_compile_definitions(transport PUBLIC HAVE_ZMQ=0)
    message(STATUS "transport: ZMQ NOT available (stub)")
endif()
