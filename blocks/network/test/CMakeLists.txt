# the socket transports need no message library; the ZMQ suite and the two-process acceptance pair build only with the
# dependency they exercise
add_ut_test(qa_SocketPacketIO)
target_link_libraries(qa_SocketPacketIO PRIVATE gr-network gr-testing)
set_tests_properties(qa_SocketPacketIO PROPERTIES TIMEOUT 180)

add_ut_test(qa_TcpByteIo)
target_link_libraries(qa_TcpByteIo PRIVATE gr-network gr-testing)
# a passing run is seconds; the ceiling has to clear the sum of the watchdog deadlines a wholly broken transport would
# spend instead, which is what the socket suites next door are set for
set_tests_properties(qa_TcpByteIo PROPERTIES TIMEOUT 180)

if(GR4_NETWORK_HAVE_LIBZMQ)
  add_ut_test(qa_ZmqPacketIO)
  target_link_libraries(qa_ZmqPacketIO PRIVATE gr-network gr-testing)

  add_ut_test(qa_ZmqStreamIO)
  target_link_libraries(qa_ZmqStreamIO PRIVATE gr-network gr-testing)
  set_tests_properties(qa_ZmqStreamIO PROPERTIES TIMEOUT 120)

  add_ut_test(qa_StreamPacketIO)
  target_link_libraries(qa_StreamPacketIO PRIVATE gr-network gr-testing)
  set_tests_properties(qa_StreamPacketIO PROPERTIES TIMEOUT 120)

  add_ut_test(qa_MessagePacketIO)
  target_link_libraries(qa_MessagePacketIO PRIVATE gr-network gr-testing)
  set_tests_properties(qa_MessagePacketIO PROPERTIES TIMEOUT 120)

  # the example graphs are loaded by id through the global registry. The test calls the init function of every family
  # they name, which takes a symbol from each shared library, so a linker that drops unused libraries keeps them
  add_ut_test(qa_StreamPacketGraphs)
  target_link_libraries(
    qa_StreamPacketGraphs
    PRIVATE gnuradio-core
            gnuradio4::gr-basic
            gnuradio4::GrBasicBlocksShared
            gnuradio4::GrMathBlocksShared
            gnuradio4::GrNetworkBlocksShared)
  set_tests_properties(
    qa_StreamPacketGraphs
    PROPERTIES TIMEOUT
               120
               ENVIRONMENT
               "EXAMPLE_GRAPHS_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../examples")

  # the acceptance driver launches the two executables in ../src as real, separate processes, so the run is told where
  # they were built and the driver is rebuilt whenever they are
  add_ut_test(qa_PacketLink)
  target_link_libraries(qa_PacketLink PRIVATE gr-network)
  add_dependencies(qa_PacketLink packet_link_tx packet_link_rx)
  set_tests_properties(
    qa_PacketLink
    PROPERTIES TIMEOUT
               120
               ENVIRONMENT
               "GR4_PACKET_LINK_TX=$<TARGET_FILE:packet_link_tx>;GR4_PACKET_LINK_RX=$<TARGET_FILE:packet_link_rx>")

  # The exported interface is only ever read from an install, so the test needs one; GR4_INSTALLED_PREFIX names a prefix
  # this tree has already been installed into and the leg is registered only where one is named. --fresh keeps a cache
  # left by an earlier run from answering for the install as it is now.
  #
  # Two steps, because the two halves of an exported interface fail in different places. A target name the installed
  # config file does not define ends the configure; an include directory the interface never carried is not missed until
  # a translation unit asks for a header, which is what the second step compiles. ctest runs the configure for whoever
  # selects the compile and does not run the compile when the configure failed.
  if(GR4_INSTALLED_PREFIX)
    add_test(
      NAME qa_NetworkExportedTarget
      COMMAND
        ${CMAKE_COMMAND} --fresh -S ${CMAKE_CURRENT_SOURCE_DIR}/consumer -B ${CMAKE_CURRENT_BINARY_DIR}/consumer -G
        ${CMAKE_GENERATOR} -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE} -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}
        -DCMAKE_PREFIX_PATH=${GR4_INSTALLED_PREFIX})
    set_tests_properties(qa_NetworkExportedTarget PROPERTIES TIMEOUT 120)
    set_tests_properties(qa_NetworkExportedTarget PROPERTIES FIXTURES_SETUP gr4_network_consumer)

    add_test(NAME qa_NetworkExportedInclude COMMAND ${CMAKE_COMMAND} --build ${CMAKE_CURRENT_BINARY_DIR}/consumer)
    # one translation unit of framework templates, which is minutes on a slow runner and seconds on a warm one
    set_tests_properties(qa_NetworkExportedInclude PROPERTIES TIMEOUT 600)
    set_tests_properties(qa_NetworkExportedInclude PROPERTIES FIXTURES_REQUIRED gr4_network_consumer)
  endif()
endif()

if(GR4_NETWORK_HAVE_LIBZMQ)
  add_executable(qa_StreamPacketPlacement qa_StreamPacketPlacement.cpp)
  target_link_libraries(
    qa_StreamPacketPlacement PRIVATE gr-network
                                     $<LINK_GROUP:RESCAN,gnuradio4::gnuradio-core,gnuradio4::gnuradio-blocklib-core>)
  add_test(NAME qa_StreamPacketPlacement COMMAND qa_StreamPacketPlacement)
  set_tests_properties(qa_StreamPacketPlacement PROPERTIES TIMEOUT 30)
endif()
