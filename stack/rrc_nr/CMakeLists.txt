set(RRC_DIR ${CMAKE_CURRENT_SOURCE_DIR})
set(NR_RRC_GRAMMAR ${RRC_DIR}/asn1/RRC-38331-180400.asn)
set(ASN1C_PREFIX "NR_")
set(LOGFILE "${CMAKE_CURRENT_BINARY_DIR}/asn1c_build.log")

message(STATUS "Build RRC NR files from ${NR_RRC_GRAMMAR}")
message(STATUS "ASN build log file: ${LOGFILE}")
execute_process(COMMAND mkdir -p ${NR_RRC_FULL_DIR}
                COMMAND bash -c "ASN1C_PREFIX=${ASN1C_PREFIX} ${ASN1C_EXEC} -pdu=all -fcompound-names -gen-UPER -no-gen-BER -no-gen-JER -no-gen-OER -gen-APER -no-gen-example -findirect-choice -D ${NR_RRC_FULL_DIR} ${NR_RRC_GRAMMAR} &> ${LOGFILE}") 
include_directories(${NR_RRC_FULL_DIR})

file(GLOB nr_rrc_source ${NR_RRC_FULL_DIR}/*.c)
file(GLOB nr_rrc_h ${NR_RRC_FULL_DIR}/*.h)
add_library(ASN1_LIB ${nr_rrc_h} ${nr_rrc_source})
target_compile_options(ASN1_LIB PRIVATE -w) # Выключает все предупреждения

add_library(nr_rrc ${CMAKE_CURRENT_SOURCE_DIR}/rrc.c)