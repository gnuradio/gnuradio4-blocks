set(GrBasicBlocks_HDRS
    include/gnuradio-4.0/basic/ClockSource.hpp
    include/gnuradio-4.0/basic/ConverterBlocks.hpp
    include/gnuradio-4.0/basic/DataSetSource.hpp
    include/gnuradio-4.0/basic/DataSetToPacket.hpp
    include/gnuradio-4.0/basic/DataSetToStream.hpp
    include/gnuradio-4.0/basic/DataSink.hpp
    include/gnuradio-4.0/basic/Decimators.hpp
    include/gnuradio-4.0/basic/DropTagKeys.hpp
    include/gnuradio-4.0/basic/FunctionGenerator.hpp
    include/gnuradio-4.0/basic/MessageDebug.hpp
    include/gnuradio-4.0/basic/NullSources.hpp
    include/gnuradio-4.0/basic/SampleDelay.hpp
    include/gnuradio-4.0/basic/IqCorrection.hpp
    include/gnuradio-4.0/basic/PacketToDataSet.hpp
    include/gnuradio-4.0/basic/RateProbe.hpp
    include/gnuradio-4.0/basic/RealToComplex.hpp
    include/gnuradio-4.0/basic/Selector.hpp
    include/gnuradio-4.0/basic/SignalGenerator.hpp
    include/gnuradio-4.0/basic/SkipHead.hpp
    include/gnuradio-4.0/basic/StreamToDataSet.hpp
    include/gnuradio-4.0/basic/SyncBlock.hpp
    include/gnuradio-4.0/basic/TagDebug.hpp
    include/gnuradio-4.0/basic/Throttle.hpp
    include/gnuradio-4.0/basic/Trigger.hpp
    include/gnuradio-4.0/basic/VectorSink.hpp
    include/gnuradio-4.0/basic/VectorSource.hpp)

set(GrBasicBlocks_LIBS gnuradio4::gr-basic)
set(GrBasicBlocks_UNREGISTERED_HDRS "")

if(PYTHON_AVAILABLE)
  list(
    APPEND
    GrBasicBlocks_HDRS
    include/gnuradio-4.0/basic/PythonBlock.hpp
    include/gnuradio-4.0/basic/PythonInterpreter.hpp)
  list(
    APPEND
    GrBasicBlocks_LIBS
    Python3::Python
    Python3::NumPy)
  # the unit that holds the library's NumPy API table defines its macro before the header's first include. It skips the
  # precompiled header, which includes the header.
  set(GrBasicBlocks_SRCS src/PythonRuntime.cpp)
  set_source_files_properties(src/PythonRuntime.cpp PROPERTIES SKIP_PRECOMPILE_HEADERS ON)
else()
  # PythonBlock.hpp uses GR_REGISTER_BLOCK but only builds with Python, so it is left out of HEADERS here. Naming it in
  # UNREGISTERED_HEADERS stops gr_add_block_library from failing the configure over a registering header it was not
  # given.
  list(APPEND GrBasicBlocks_UNREGISTERED_HDRS include/gnuradio-4.0/basic/PythonBlock.hpp)
endif()

add_library(gr-basic INTERFACE ${GrBasicBlocks_HDRS})
add_library(gnuradio4::gr-basic ALIAS gr-basic)
target_link_libraries(gr-basic INTERFACE gnuradio4::gnuradio-core gnuradio4::gnuradio-algorithm gr-math-headers)
target_include_directories(gr-basic INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/>
                                              $<INSTALL_INTERFACE:include/>)
install(TARGETS gr-basic EXPORT gnuradio4Targets)
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/gnuradio-4.0/basic"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/gnuradio-4.0")

gr_add_block_library(
  GrBasicBlocks
  MAKE_SHARED_LIBRARY
  ${GR4_BLOCK_STATIC_LIBRARY}
  HEADERS
  ${GrBasicBlocks_HDRS}
  SOURCES
  ${GrBasicBlocks_SRCS}
  UNREGISTERED_HEADERS
  ${GrBasicBlocks_UNREGISTERED_HDRS}
  LINK_LIBRARIES
  ${GrBasicBlocks_LIBS})

if(TARGET gnuradio4::GrBasicBlocksShared AND ENABLE_TESTING)
  add_subdirectory(test)
endif()

if(ENABLE_EXAMPLES)
  add_subdirectory(benchmarks)
endif()
