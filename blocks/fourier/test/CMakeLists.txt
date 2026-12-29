add_ut_test(qa_fourier)
# SimdFFT's always_inline helpers need the inliner depth -O2 provides; at -O1 the unresolved indirect call is a hard
# error.
gr_pin_test_optimization(qa_fourier -O2)
target_link_libraries(qa_fourier PRIVATE gr-fourier gr-testing)

add_ut_test(qa_FrequencyCompressor)
target_compile_options(qa_FrequencyCompressor PRIVATE $<$<NOT:$<CONFIG:Debug>>:-O2>)
target_link_libraries(qa_FrequencyCompressor PRIVATE gr-fourier gr-testing)

# The divisor of 1 copies the input. The same graph with a refused frame or divisor ends with an error that names the
# setting.
gr_add_graph_test(
  graph_fourier_frequency_compressor
  graphs/frequency-compressor.yaml
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrFourierBlocksShared>)
gr_add_failing_graph_test(
  graph_fourier_refused_compressor_frame
  graphs/frequency-compressor.yaml
  "'compressor': frame"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrFourierBlocksShared>
  SET
  "compressor.frame=!!uint32 1000")
gr_add_failing_graph_test(
  graph_fourier_refused_compressor_divisor
  graphs/frequency-compressor.yaml
  "'compressor': divisor"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrFourierBlocksShared>
  SET
  "compressor.divisor=!!uint32 512"
  "compressor.frame=!!uint32 1024")
