include_directories("${CMAKE_CURRENT_SOURCE_DIR}")
include_directories("${CMAKE_CURRENT_SOURCE_DIR}/radio")

set(PHY_SMALLBLOCKSRC
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrSmallBlock/encodeSmallBlock.c
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrSmallBlock/decodeSmallBlock.c
)
set(PHY_TURBOIF
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/coding_load.c
)

set(PHY_NRLDPC_CODINGIF
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrLDPC_coding/nrLDPC_coding_interface_load.c
)

add_library(dfts MODULE ${CMAKE_CURRENT_SOURCE_DIR}/TOOLS/oai_dfts.c ${CMAKE_CURRENT_SOURCE_DIR}/TOOLS/oai_dfts_neon.c)

add_library(crc_byte SHARED ${CMAKE_CURRENT_SOURCE_DIR}/CODING/crc_byte.c)

set(PHY_POLARSRC
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrPolar_tools/nr_polar_init.c
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrPolar_tools/nr_bitwise_operations.c
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrPolar_tools/nr_crc_byte.c
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrPolar_tools/nr_polar_decoder.c
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrPolar_tools/nr_polar_decoding_tools.c
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrPolar_tools/nr_polar_encoder.c
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrPolar_tools/nr_polar_interleaving_pattern.c
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrPolar_tools/nr_polar_kernal_operation.c
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrPolar_tools/nr_polar_kronecker_power_matrices.c
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrPolar_tools/nr_polar_matrix_and_array.c
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrPolar_tools/nr_polar_procedures.c
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nrPolar_tools/nr_polar_sequence_pattern.c
)
set(PHY_NR_SRC_COMMON
  ${CMAKE_CURRENT_SOURCE_DIR}/CODING/nr_segmentation.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_tbs_tools.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_prach_common.c
  ${CMAKE_CURRENT_SOURCE_DIR}/nr_phy_common/src/nr_phy_common_csirs.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_scrambling.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_REFSIG/refsig.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_UE_TRANSPORT/srs_modulation_nr.c
  ${CMAKE_CURRENT_SOURCE_DIR}/TOOLS/dfts_load.c
)

set(PHY_NR_SRC
  ${CMAKE_CURRENT_SOURCE_DIR}/MODULATION/ofdm_mod.c
  ${CMAKE_CURRENT_SOURCE_DIR}/INIT/nr_init.c
  ${CMAKE_CURRENT_SOURCE_DIR}/INIT/nr_parms.c
  ${CMAKE_CURRENT_SOURCE_DIR}/MODULATION/nr_modulation.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_prs.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_pss.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_sss.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_pbch.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_dci.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_dci_tools.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_dlsch.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_dlsch_tools.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_dlsch_coding.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_ulsch_decoding.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_ulsch.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_sch_dmrs.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_prach.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_ulsch_llr_computation.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_ulsch_demodulation.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_REFSIG/ul_ref_seq_nr.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_REFSIG/nr_dmrs_rx.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_REFSIG/nr_gen_mod_table.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_REFSIG/dmrs_nr.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_REFSIG/ptrs_nr.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_ESTIMATION/nr_ul_channel_estimation.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_ESTIMATION/nr_freq_equalization.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_ESTIMATION/nr_measurements_gNB.c
  ${CMAKE_CURRENT_SOURCE_DIR}/TOOLS/file_output.c
  ${CMAKE_CURRENT_SOURCE_DIR}/TOOLS/log2_approx.c
  ${CMAKE_CURRENT_SOURCE_DIR}/TOOLS/cdot_prod.c
  ${CMAKE_CURRENT_SOURCE_DIR}/TOOLS/signal_energy.c
  ${CMAKE_CURRENT_SOURCE_DIR}/TOOLS/dB_routines.c
  ${CMAKE_CURRENT_SOURCE_DIR}/TOOLS/sqrt.c
  ${CMAKE_CURRENT_SOURCE_DIR}/TOOLS/oai_arith_operations.c
  ${PHY_POLARSRC}
  ${PHY_SMALLBLOCKSRC}
  ${PHY_NRLDPC_CODINGIF}
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/pucch_rx.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/srs_rx.c
  ${CMAKE_CURRENT_SOURCE_DIR}/NR_TRANSPORT/nr_uci_tools_common.c
)

add_subdirectory(nr_phy_common)
add_subdirectory(TOOLS)
add_subdirectory(NR_TRANSPORT)
add_subdirectory(CODING)
add_subdirectory(MODULATION)

add_library(PHY_NR_COMMON ${PHY_NR_SRC_COMMON})
target_link_libraries(PHY_NR_COMMON PUBLIC UTIL)

add_library(PHY_NR STATIC ${PHY_NR_SRC})
target_link_libraries(PHY_NR nr_phy_common PHY_NR_COMMON crc_byte ldpc)
