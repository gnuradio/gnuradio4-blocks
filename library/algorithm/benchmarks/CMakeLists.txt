function(add_gr_benchmark BM_NAME)
  add_benchmark(${BM_NAME})
  target_link_libraries(
    ${BM_NAME}
    PRIVATE gnuradio-options
            gnuradio-core
            gnuradio-algorithm
            ut
            ut-benchmark)

  if(EMSCRIPTEN)
    # WebAssembly SIMD (128-bit) + optimisation for benches
    target_compile_options(${BM_NAME} PRIVATE -O2 -msimd128)
    target_link_options(${BM_NAME} PRIVATE -msimd128)

    # (optional) Relaxed SIMD if your toolchain supports it
    include(CheckCXXCompilerFlag)
    check_cxx_compiler_flag("-mrelaxed-simd" HAS_RELAXED_SIMD)
    if(HAS_RELAXED_SIMD)
      target_compile_options(${BM_NAME} PRIVATE -mrelaxed-simd)
      target_link_options(${BM_NAME} PRIVATE -mrelaxed-simd)
    endif()
  elseif(MSVC)
    # MSVC has no -march=native, and forcing /O2 collides with the Debug config's /RTC1 (D8016), so optimisation is left
    # to CMAKE_BUILD_TYPE there -- build benchmarks in Release for real numbers.
  elseif(CMAKE_CROSSCOMPILING)
    target_compile_options(${BM_NAME} PRIVATE -O2)
  else()
    target_compile_options(${BM_NAME} PRIVATE -O2 -march=native)
  endif()
endfunction()

add_gr_benchmark(bm_fft)
add_gr_benchmark(bm_fft_backends)
add_gr_benchmark(bm_fft_size_switch)
add_gr_benchmark(bm_pffft)
add_gr_benchmark(bm_svd)
add_gr_benchmark(bm_hermitian)
add_gr_benchmark(bm_tensor)
add_gr_benchmark(bm_signal_generators)
add_gr_benchmark(bm_Phasor)
add_gr_benchmark(bm_FrequencySchedule)
add_gr_benchmark(bm_FractionalDelay)
add_gr_benchmark(bm_PolyphaseResampler)
add_gr_benchmark(bm_FrequencyDomainFilter)
add_gr_benchmark(bm_TrajectoryFile)
add_gr_benchmark(bm_algorithm_Kurtosis)
add_gr_benchmark(bm_algorithm_PhaseUnwrap)
add_gr_benchmark(bm_algorithm_PolarizationCombiner)
add_gr_benchmark(bm_algorithm_Autocorrelation)
add_gr_benchmark(bm_Interleaver)
add_gr_benchmark(bm_algorithm_RealToComplex)
