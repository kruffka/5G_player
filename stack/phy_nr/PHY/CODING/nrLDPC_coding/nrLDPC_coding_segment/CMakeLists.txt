add_library(ldpc_segment STATIC
  nr_rate_matching.c
  nrLDPC_coding_segment_decoder.c
  nrLDPC_coding_segment_encoder.c
)
target_link_libraries(ldpc_segment ldpc ldpc_gen_HEADERS)

#ensure that the T header files are generated before targets depending on them
if (${T_TRACER})
  add_dependencies(ldpc_segment generate_T)
endif (${T_TRACER})
