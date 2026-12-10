add_library(gr-fileio INTERFACE)
add_library(gnuradio4::gr-fileio ALIAS gr-fileio)
target_link_libraries(gr-fileio INTERFACE gnuradio4::gnuradio-core gnuradio4::gnuradio-algorithm)
target_include_directories(gr-fileio INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/>
                                               $<INSTALL_INTERFACE:include/>)
install(TARGETS gr-fileio EXPORT gnuradio4Targets)
set(GrFileIo_INSTALL_EXCLUDE)
if(WIN32)
  # FdSource and FdSink require POSIX descriptors and poll()
  set(GrFileIo_INSTALL_EXCLUDE PATTERN "FdIo.hpp" EXCLUDE)
endif()
install(
  DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/gnuradio-4.0/fileio"
  DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/gnuradio-4.0"
  ${GrFileIo_INSTALL_EXCLUDE})

set(GrFileIoBlocks_HDRS include/gnuradio-4.0/fileio/BasicFileIo.hpp include/gnuradio-4.0/fileio/WavBlocks.hpp)
set(GrFileIoBlocks_UNREGISTERED_HDRS "")
if(WIN32)
  # gr_add_block_library generates block registration code from the files in HEADERS. To catch a header someone forgot
  # to list, it also scans include/ and fails the configure if any file using GR_REGISTER_BLOCK is missing. FdIo.hpp is
  # left out of HEADERS on Windows on purpose, so name it in UNREGISTERED_HEADERS to have the scan skip it.
  list(APPEND GrFileIoBlocks_UNREGISTERED_HDRS include/gnuradio-4.0/fileio/FdIo.hpp)
else()
  list(APPEND GrFileIoBlocks_HDRS include/gnuradio-4.0/fileio/FdIo.hpp)
endif()

gr_add_block_library(
  GrFileIoBlocks
  MAKE_SHARED_LIBRARY
  ${GR4_BLOCK_STATIC_LIBRARY}
  SPLIT_BLOCK_INSTANTIATIONS
  HEADERS
  ${GrFileIoBlocks_HDRS}
  UNREGISTERED_HEADERS
  ${GrFileIoBlocks_UNREGISTERED_HDRS}
  LINK_LIBRARIES
  gnuradio4::gr-fileio)

if(TARGET gnuradio4::GrFileIoBlocksShared AND ENABLE_TESTING)
  add_subdirectory(test)
endif()
