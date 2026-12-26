add_library(gr-filter INTERFACE)
add_library(gnuradio4::gr-filter ALIAS gr-filter)
target_link_libraries(gr-filter INTERFACE gnuradio4::gnuradio-core gnuradio4::gnuradio-algorithm)
target_include_directories(gr-filter INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/>
                                               $<INSTALL_INTERFACE:include/>)
install(TARGETS gr-filter EXPORT gnuradio4Targets)
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/gnuradio-4.0/filter"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/gnuradio-4.0")

gr_add_block_library(
  GrFilterBlocks
  MAKE_SHARED_LIBRARY
  ${GR4_BLOCK_STATIC_LIBRARY}
  HEADERS
  include/gnuradio-4.0/filter/ArbitraryRateResampler.hpp
  include/gnuradio-4.0/filter/Channelizer.hpp
  include/gnuradio-4.0/filter/DcBlocker.hpp
  include/gnuradio-4.0/filter/DesignedFilter.hpp
  include/gnuradio-4.0/filter/FftFilter.hpp
  include/gnuradio-4.0/filter/FirFilter.hpp
  include/gnuradio-4.0/filter/FrequencyEstimator.hpp
  include/gnuradio-4.0/filter/RationalResampler.hpp
  include/gnuradio-4.0/filter/SavitzkyGolayFilter.hpp
  include/gnuradio-4.0/filter/StagedDecimator.hpp
  include/gnuradio-4.0/filter/SvdDenoiser.hpp
  include/gnuradio-4.0/filter/time_domain_filter.hpp
  LINK_LIBRARIES
  gr-filter
  gnuradio4::gnuradio-algorithm)
# The precompiled header reaches the vendored PocketFFT through FrequencyEstimator.hpp; cmake/CompilerWarnings.cmake
# turns -Wnull-dereference off for it under GCC 14.
if(TARGET GrFilterBlocksObject)
  set_target_properties(GrFilterBlocksObject PROPERTIES GR_PCH_INCLUDES_POCKETFFT ON)
endif()

if(TARGET gnuradio4::GrFilterBlocksShared AND ENABLE_TESTING)
  add_subdirectory(test)
endif()

if(ENABLE_EXAMPLES)
  add_subdirectory(benchmarks)
endif()
