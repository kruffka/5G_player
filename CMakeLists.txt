cmake_minimum_required(VERSION 3.22)
project(5g_player)

include("cmake/macros.cmake")
include(FetchContent)

set(APP_DIR ${CMAKE_CURRENT_SOURCE_DIR})

option(BUILD_SHARED_LIBS "Build using shared libraries" OFF)

# Число компонентных несущих (сот) gNB, поддерживаемых стендом.
# 4 = CC0..CC3 (см. configs/*_4cc_*.json, beam_to_cc(), per-CC DL_req/TX_req).
set(MAX_NUM_CCS 4 CACHE STRING "max component carriers per gNB (MAX_NUM_CCs)")
add_definitions("-DMAX_NUM_CCs=${MAX_NUM_CCS}")

# Размер inline-буфера TLV в nfapi_nr_tx_data_request_tlv_t (в 32-битных словах).
# Стандарт SCF222 закладывает 38016 слов (152 КБ) на TLV; стенду это не нужно
# (макс. TB ~10 КБ при 66 PRB), а память NR_Sched_Rsp_t умножается на число CC
# и на глубину очереди задержки NTN (см. src/sim/model.c: rsp_item/пул).
# Проверка переполнения — AssertFatal в gNB_scheduler_bh/dsch/RA при записи TB.
set(NFAPI_TX_TLV_WORDS 4096 CACHE STRING "nfapi TX TLV inline buffer size, 32-bit words")
add_definitions("-DNFAPI_NR_MAX_TX_TLV_WORDS=${NFAPI_TX_TLV_WORDS}")

add_definitions("-DNB_ANTENNAS_RX=1")
add_definitions("-DNB_ANTENNAS_TX=1")

# Ревизия git на момент КОНФИГУРАЦИИ CMake — только для отчёта в логе
# ([BUILD] ..., см. src/core/build_info.c). Точный идентификатор кода —
# SHA-256 самого бинарника, он печатается вместе с ревизией; незакоммиченные
# правки в ревизии не видны, поэтому добавлен маркер "+dirty".
execute_process(COMMAND git rev-parse --short=12 HEAD
                WORKING_DIRECTORY ${APP_DIR}
                OUTPUT_VARIABLE SIM_GIT_REV
                OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET RESULT_VARIABLE SIM_GIT_RC)
if (SIM_GIT_RC EQUAL 0)
  execute_process(COMMAND git status --porcelain
                  WORKING_DIRECTORY ${APP_DIR}
                  OUTPUT_VARIABLE SIM_GIT_STATUS
                  OUTPUT_STRIP_TRAILING_WHITESPACE
                  ERROR_QUIET)
  if (NOT SIM_GIT_STATUS STREQUAL "")
    set(SIM_GIT_REV "${SIM_GIT_REV}+dirty")
  endif()
else()
  set(SIM_GIT_REV "unknown")
endif()
message(STATUS "SIM_GIT_REV = ${SIM_GIT_REV}")
add_definitions("-DSIM_GIT_REV=\"${SIM_GIT_REV}\"")

option(SANITIZE_ADDRESS "enable the address sanitizer (ASan)" OFF)
if (SANITIZE_ADDRESS)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fsanitize=address -fno-omit-frame-pointer -fno-common")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize=address -fno-omit-frame-pointer -fno-common")
endif ()

# third-party
option(ENABLE_GUI "GUI to I/O params and plots" ON)
option(INSTALL_ASN1C "Download and install ASN1C" OFF)

# cJSON for config
FetchContent_Declare(
  cJSON
  GIT_REPOSITORY https://github.com/DaveGamble/cJSON.git
  GIT_TAG        master 
)
FetchContent_MakeAvailable(cJSON)

include_directories(${cJSON_SOURCE_DIR})
include_directories(${APP_DIR})
include_directories(${APP_DIR}/src)
include_directories(${APP_DIR}/src/core)
include_directories(${APP_DIR}/src/core/time)
include_directories(${APP_DIR}/src/core/config)
include_directories(${APP_DIR}/src/core/log)
include_directories(${APP_DIR}/src/core/threadPool)
include_directories(${APP_DIR}/nfapi/open-nFAPI/nfapi/public_inc/)

include_directories(${APP_DIR}/stack/mac_nr/NR_MAC_COMMON/) # nr_common.h for PHY/MAC


set(NR_RRC_FULL_DIR ${CMAKE_CURRENT_BINARY_DIR}/NR_RRC_MESSAGES)
include_directories(${NR_RRC_FULL_DIR})


# ASN1C
if (INSTALL_ASN1C)
  message(STATUS "Downloading and installing ans1c from source")
  FetchContent_Declare(
    asn1c
    GIT_REPOSITORY https://github.com/mouse07410/asn1c
    GIT_TAG        940dd5fa9f3917913fd487b13dfddfacd0ded06e 
  )
  FetchContent_MakeAvailable(asn1c)

  # autoconf needed: 
  # sudo apt install autoconf libtool bison byacc flex -y
  execute_process(WORKING_DIRECTORY ${asn1c_SOURCE_DIR} COMMAND autoreconf -iv)
  execute_process(WORKING_DIRECTORY ${asn1c_SOURCE_DIR} COMMAND ./configure)
  execute_process(WORKING_DIRECTORY ${asn1c_SOURCE_DIR} COMMAND make -j8)
  execute_process(WORKING_DIRECTORY ${asn1c_SOURCE_DIR} COMMAND sudo make install)
endif()

find_program(ASN1C_EXEC_PATH asn1c HINTS /opt/asn1c/bin)
set(ASN1C_EXEC ${ASN1C_EXEC_PATH} CACHE FILEPATH "path to asn1c executable")
if(NOT ASN1C_EXEC)
    message(FATAL_ERROR "No asn1c found!
  You might want to re-run cmake .. -DINSTALL_ASN1C=1
  Or provide a path to asn1c using
  cmake .. ... --cmake-opt -DASN1C_EXEC=/path/to/asn1c
")
endif()

check_option(${ASN1C_EXEC} -gen-APER ASN1C_EXEC)
check_option(${ASN1C_EXEC} -no-gen-UPER ASN1C_EXEC)
check_option(${ASN1C_EXEC} -no-gen-JER ASN1C_EXEC)
check_option(${ASN1C_EXEC} -no-gen-BER ASN1C_EXEC)
check_option(${ASN1C_EXEC} -no-gen-OER ASN1C_EXEC)

if (ASN_DEBUG)
  add_definitions(-DASN_EMIT_DEBUG=1)
endif()

# SIMDE support
# add_boolean_option(SIMDE_ENABLE True "Enable AVX2 support")
set(SIMDE_PREFIX "5g_nrue/third-party/simde")

include_directories("${APP_DIR}/third-party/simde/")
include_directories("${APP_DIR}/third-party/")


# FAPI
#################################
set (NFAPI_DIR       ${APP_DIR}/nfapi/open-nFAPI)
set (NFAPI_USER_DIR  ${APP_DIR}/nfapi/oai_integration)

include_directories("${NFAPI_DIR}/nfapi/public_inc")
include_directories("${NFAPI_DIR}/common/public_inc")
include_directories("${NFAPI_DIR}/pnf/public_inc")
include_directories("${NFAPI_DIR}/nfapi/inc")
include_directories("${NFAPI_DIR}/sim_common/inc")
include_directories("${NFAPI_DIR}/pnf_sim/inc")

set(NFAPI_SRC
  ${NFAPI_DIR}/nfapi/src/nfapi_p4.c
  ${NFAPI_DIR}/nfapi/src/nfapi_p5.c
  ${NFAPI_DIR}/nfapi/src/nfapi_p7.c
)
add_library(NFAPI_LIB ${NFAPI_SRC})
target_link_libraries(NFAPI_LIB PUBLIC nfapi_common)
target_link_libraries(NFAPI_LIB PUBLIC nr_fapi_p5 nr_fapi_p7 z)

if(OAI_WLS)
  target_compile_definitions(NFAPI_LIB PRIVATE ENABLE_WLS)
else()
  target_compile_definitions(NFAPI_LIB PRIVATE ENABLE_SOCKET)
endif()
include_directories(${NFAPI_DIR}/nfapi/public_inc)
include_directories(${NFAPI_DIR}/nfapi/inc)

set(NFAPI_PNF_SRC
  ${NFAPI_DIR}/pnf/src/pnf.c
  ${NFAPI_DIR}/pnf/src/pnf_interface.c
  ${NFAPI_DIR}/pnf/src/pnf_p7.c
  ${NFAPI_DIR}/pnf/src/pnf_p7_interface.c
)
add_library(NFAPI_PNF_LIB ${NFAPI_PNF_SRC})
target_link_libraries(NFAPI_PNF_LIB PUBLIC nr_fapi_p7)

if(OAI_WLS)
  target_compile_definitions(NFAPI_PNF_LIB PRIVATE ENABLE_WLS)
endif()
include_directories(${NFAPI_DIR}/pnf/public_inc)
include_directories(${NFAPI_DIR}/pnf/inc)

set(NFAPI_VNF_SRC
  ${NFAPI_DIR}/vnf/src/vnf.c
  ${NFAPI_DIR}/vnf/src/vnf_interface.c
  ${NFAPI_DIR}/vnf/src/vnf_p7.c
  ${NFAPI_DIR}/vnf/src/vnf_p7_interface.c
)
add_library(NFAPI_VNF_LIB ${NFAPI_VNF_SRC})
target_link_libraries(NFAPI_VNF_LIB PRIVATE nr_fapi_p5 nr_fapi_p7)
if(OAI_AERIAL)
  target_compile_definitions(NFAPI_VNF_LIB PRIVATE ENABLE_AERIAL)
endif()
include_directories(${NFAPI_DIR}/vnf/public_inc)
include_directories(${NFAPI_DIR}/vnf/inc)

if(OAI_WLS)
  target_compile_definitions(NFAPI_VNF_LIB PRIVATE ENABLE_WLS)
endif()

# nFAPI user defined code
#############################
set(NFAPI_USER_SRC
  ${NFAPI_USER_DIR}/nfapi.c
  ${NFAPI_USER_DIR}/nfapi_pnf.c
  ${NFAPI_USER_DIR}/nfapi_vnf.c
  ${NFAPI_USER_DIR}/gnb_ind_vars.c
)
add_library(NFAPI_USER_LIB ${NFAPI_USER_SRC})
if(OAI_WLS)
  target_compile_definitions(NFAPI_USER_LIB PRIVATE ENABLE_WLS)
elseif (OAI_AERIAL)
  target_compile_definitions(NFAPI_USER_LIB PRIVATE ENABLE_AERIAL)
else()
  target_compile_definitions(NFAPI_USER_LIB PRIVATE ENABLE_SOCKET)
endif()
target_link_libraries(NFAPI_USER_LIB PRIVATE UTIL)
target_link_libraries(NFAPI_USER_LIB PRIVATE nr_fapi_p7)
include_directories(${NFAPI_USER_DIR})

add_subdirectory(nfapi)
set(FAPI_LIBS NFAPI_LIB NFAPI_VNF_LIB NFAPI_PNF_LIB NFAPI_USER_LIB)

# IMGUI
if (${ENABLE_GUI})
  # Дополнительные зависимости (GLFW и OpenGL)
  find_package(glfw3 REQUIRED)
  find_package(OpenGL REQUIRED)
  message(STATUS "Using imgui 1.92.9 and h3 v4.5.0")
  set(FETCHCONTENT_QUIET OFF)

  FetchContent_Declare(
      imgui
      GIT_REPOSITORY https://github.com/ocornut/imgui.git
      GIT_TAG        v1.92.9
  )
  FetchContent_MakeAvailable(imgui)

  FetchContent_Declare(
    h3
    GIT_REPOSITORY https://github.com/uber/h3.git
    GIT_TAG        v4.5.0
  )
  FetchContent_MakeAvailable(h3)
  include_directories(${h3_BINARY_DIR}/src/h3lib/include/)
  message(STATUS "GUI is enabled")
  add_definitions(-DENABLE_GUI=1)
  include_directories(${imgui_SOURCE_DIR}/)
  include_directories(${imgui_SOURCE_DIR}/backends)

  add_subdirectory(${APP_DIR}/src/gui)
  include_directories(${APP_DIR}/src/gui)
endif(${ENABLE_GUI})

set(SCHED_NR_UE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/stack/phy_nr/SCHED_NR_UE)
set(SCHED_SRC_NR_UE
  # ${SCHED_NR_UE_DIR}/phy_procedures_nr_ue.c
  # ${SCHED_NR_UE_DIR}/phy_procedures_nr_ue_sl.c
  ${SCHED_NR_UE_DIR}/fapi_nr_ue_l1.c
  ${SCHED_NR_UE_DIR}/harq_nr.c
  stack/mac_nr/PHY_INTERFACE/queue_t.c
  # ${SCHED_NR_UE_DIR}/pucch_uci_ue_nr.c
)
add_library(SCHED_NR_UE ${SCHED_SRC_NR_UE})


# 5G stack
include_directories(${APP_DIR}/stack/phy_nr)
include_directories(${APP_DIR}/stack/phy_nr/PHY)

add_compile_options(-march=native) #-mavx2 -mfma

add_subdirectory(${APP_DIR}/stack)

# nr model api
add_subdirectory(${APP_DIR}/src)

# examples
add_subdirectory(${APP_DIR}/examples)

# tests
add_executable(test_bler ${APP_DIR}/tests/test_bler.c)
target_link_libraries(test_bler sim)

add_executable(test_sdm ${APP_DIR}/tests/test_sdm.c)
target_link_libraries(test_sdm sim)

# Юнит-тест бортового правила MCS по таблице поправок δ_m(σ,p*) (pred_mcs_rule=4):
# решения и стоимость против точной квадратуры (pred_mcs_rule=2) на сетке сценариев
# (181×30 = 5430 точек) и fallback при p* вне {0.05, 0.10}. См. tests/test_rule_lut.c.
add_executable(test_rule_lut ${APP_DIR}/tests/test_rule_lut.c)
target_link_libraries(test_rule_lut sim)

# Unit-тест учёта UL in-flight (дефект A3 «регрессия восходящей линии»):
# каждый грант обязан вернуться из sched_ul_bytes ровно один раз, в том числе
# при CRC fail в режиме без HARQ-фидбека. Нужен только заголовок контракта
# (stack/mac_nr/NR_MAC_gNB/ul_inflight.h), стек MAC не линкуется.
add_executable(test_ul_inflight ${APP_DIR}/tests/test_ul_inflight.c)
add_test(NAME ul_inflight_accounting COMMAND test_ul_inflight)

add_executable(test_cell_hop_ul_gate ${APP_DIR}/tests/test_cell_hop_ul_gate.c)
add_test(NAME cell_hop_ul_gate COMMAND test_cell_hop_ul_gate)

# Unit-тест RLC AM (уровень API): сброс SN-пространства при re-establishment
# (дефект A1 «расхождение по нулевому SN после повторного подключения»).
# Модель не нужна: тест создаёт AM-сущности напрямую и прогоняет обмен SDU/PDU
# через реальный API (recv_sdu -> generate_pdu -> recv_pdu).
add_executable(test_rlc_am ${APP_DIR}/tests/test_rlc_am.c)
target_link_libraries(test_rlc_am nr_rlc UTIL)
add_test(NAME rlc_am_reestablish COMMAND test_rlc_am)
