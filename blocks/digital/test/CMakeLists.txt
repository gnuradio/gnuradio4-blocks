add_ut_test(qa_AccessCodeCorrelator)
target_link_libraries(qa_AccessCodeCorrelator PRIVATE gr-digital gr-testing)

add_ut_test(qa_ConstellationBlocks)
target_link_libraries(qa_ConstellationBlocks PRIVATE gr-digital gr-testing)

add_ut_test(qa_CpmModulate)
target_link_libraries(
  qa_CpmModulate
  PRIVATE gr-digital
          gr-analog
          gr-filter
          gr-sync
          gr-channel
          gr-testing)

add_ut_test(qa_CrcBlocks)
target_link_libraries(qa_CrcBlocks PRIVATE gr-digital gr-testing)

add_ut_test(qa_DelimiterExtractor)
target_link_libraries(qa_DelimiterExtractor PRIVATE gr-digital gr-testing)

add_ut_test(qa_DelimiterFramer)
target_link_libraries(qa_DelimiterFramer PRIVATE gr-digital gr-testing)

add_ut_test(qa_DifferentialCoding)
target_link_libraries(qa_DifferentialCoding PRIVATE gr-digital gr-testing)

add_ut_test(qa_LengthHeaderFramer)
target_link_libraries(qa_LengthHeaderFramer PRIVATE gr-digital gr-testing)

add_ut_test(qa_LinearEqualizer)
target_link_libraries(qa_LinearEqualizer PRIVATE gr-digital gr-channel gr-testing)

add_ut_test(qa_Manchester)
target_link_libraries(qa_Manchester PRIVATE gr-digital gr-testing)

add_ut_test(qa_ManchesterCombine)
target_link_libraries(qa_ManchesterCombine PRIVATE gr-digital gr-testing)

add_ut_test(qa_PacketFramer)
target_link_libraries(qa_PacketFramer PRIVATE gr-digital gr-testing)

add_ut_test(qa_PamSymbols)
target_link_libraries(qa_PamSymbols PRIVATE gr-digital gr-testing)

add_ut_test(qa_PreambleCorrelator)
target_link_libraries(qa_PreambleCorrelator PRIVATE gr-digital gr-testing)

add_ut_test(qa_Scrambler)
target_link_libraries(qa_Scrambler PRIVATE gr-digital gr-testing)

add_ut_test(qa_SignalQuality)
target_link_libraries(qa_SignalQuality PRIVATE gr-digital gr-testing)

add_ut_test(qa_ModemDemo)
target_link_libraries(
  qa_ModemDemo
  PRIVATE gr-digital
          gr-channel
          gr-filter
          gr-sync
          gr-testing)

# The digital family's graph cases are run by rungraph. Each case loads the digital plugin beside the testing and basic
# plugins.
function(gr_digital_graph_test TEST_NAME GRAPH)
  gr_add_graph_test(
    ${TEST_NAME}
    ${GRAPH}
    PLUGIN_DIRS
    $<TARGET_FILE_DIR:GrDigitalBlocksShared>
    ${ARGN})
endfunction()

# Each graph runs to the end when every sink receives what it expects.
gr_digital_graph_test(graph_digital_crc_round_trip graphs/crc-round-trip.yaml)
gr_digital_graph_test(graph_digital_crc_append graphs/crc-append.yaml)
gr_digital_graph_test(graph_digital_crc_corruption graphs/crc-corruption.yaml)
gr_digital_graph_test(graph_digital_crc_guard graphs/crc-guard.yaml)
gr_digital_graph_test(graph_digital_crc_skip graphs/crc-skip.yaml)
gr_digital_graph_test(graph_digital_crc_records graphs/crc-records.yaml)
gr_digital_graph_test(graph_digital_crc_settings graphs/crc-settings.yaml)
gr_digital_graph_test(graph_digital_delimiter_extractor_records graphs/delimiter-extractor-records.yaml)
gr_digital_graph_test(graph_digital_delimiter_extractor_refusals graphs/delimiter-extractor-refusals.yaml)
gr_digital_graph_test(graph_digital_delimiter_extractor_recovery graphs/delimiter-extractor-recovery.yaml)
gr_digital_graph_test(graph_digital_delimiter_extractor_triggers graphs/delimiter-extractor-triggers.yaml)
gr_digital_graph_test(graph_digital_delimiter_extractor_sequence graphs/delimiter-extractor-sequence.yaml)
gr_digital_graph_test(graph_digital_delimiter_extractor_events graphs/delimiter-extractor-events.yaml)
gr_digital_graph_test(graph_digital_delimiter_extractor_stuffing graphs/delimiter-extractor-stuffing.yaml)
gr_digital_graph_test(graph_digital_delimiter_extractor_crc graphs/delimiter-extractor-crc.yaml)
gr_digital_graph_test(graph_digital_delimiter_extractor_settings graphs/delimiter-extractor-settings.yaml)
gr_digital_graph_test(graph_digital_delimiter_framer_hdlc graphs/delimiter-framer-hdlc.yaml)
gr_digital_graph_test(graph_digital_delimiter_framer_loopback graphs/delimiter-framer-loopback.yaml)
gr_digital_graph_test(graph_digital_delimiter_framer_fcs graphs/delimiter-framer-fcs.yaml)
gr_digital_graph_test(graph_digital_delimiter_framer_ones graphs/delimiter-framer-ones.yaml)
gr_digital_graph_test(graph_digital_delimiter_framer_records graphs/delimiter-framer-records.yaml)
gr_digital_graph_test(graph_digital_delimiter_framer_settings graphs/delimiter-framer-settings.yaml)
gr_digital_graph_test(graph_digital_pam_slicer graphs/pam-slicer.yaml)
gr_digital_graph_test(graph_digital_pam_settings graphs/pam-settings.yaml)
gr_digital_graph_test(graph_digital_constellation_chain graphs/constellation-chain.yaml)
gr_digital_graph_test(graph_digital_cpm_modulate graphs/cpm-modulate.yaml)
gr_digital_graph_test(graph_digital_signal_quality graphs/signal-quality.yaml)

# The settings graphs with settings changed that the block accepts.
gr_digital_graph_test(
  graph_digital_accepted_crc_append_width_8
  graphs/crc-settings.yaml
  SET
  "append_block.width=!!uint32 8"
  "append_block.poly=!!uint64 7")
gr_digital_graph_test(
  graph_digital_accepted_crc_append_width_16
  graphs/crc-settings.yaml
  SET
  "append_block.width=!!uint32 16"
  "append_block.poly=!!uint64 7")
gr_digital_graph_test(
  graph_digital_accepted_crc_append_width_24
  graphs/crc-settings.yaml
  SET
  "append_block.width=!!uint32 24"
  "append_block.poly=!!uint64 7")
gr_digital_graph_test(
  graph_digital_accepted_crc_append_width_32
  graphs/crc-settings.yaml
  SET
  "append_block.width=!!uint32 32"
  "append_block.poly=!!uint64 7")
gr_digital_graph_test(
  graph_digital_accepted_crc_append_width_64
  graphs/crc-settings.yaml
  SET
  "append_block.width=!!uint32 64"
  "append_block.poly=!!uint64 7")

# The settings graphs with settings changed that the block refuses, on the block's reason.
gr_add_failing_graph_test(
  graph_digital_refused_cpm_bt
  graphs/cpm-modulate.yaml
  "block 'gaussian_modulator': bt: "
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "gaussian_modulator.bt=0.0")
gr_add_failing_graph_test(
  graph_digital_refused_evm_meter_arity
  graphs/signal-quality.yaml
  "block 'evm_meter': arity: "
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "evm_meter.constellation=psk"
  "evm_meter.arity=!!uint32 6")
gr_add_failing_graph_test(
  graph_digital_refused_snr_estimator_arity
  graphs/signal-quality.yaml
  "block 'snr_meter': arity: "
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "snr_meter.constellation=psk"
  "snr_meter.arity=!!uint32 6")
gr_add_failing_graph_test(
  graph_digital_refused_crc_append_width_0
  graphs/crc-settings.yaml
  "block 'append_block': width: out of range .8, 64.: 0"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "append_block.width=!!uint32 0")
gr_add_failing_graph_test(
  graph_digital_refused_crc_append_width_1
  graphs/crc-settings.yaml
  "block 'append_block': width: out of range .8, 64.: 1"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "append_block.width=!!uint32 1")
gr_add_failing_graph_test(
  graph_digital_refused_crc_append_width_2
  graphs/crc-settings.yaml
  "block 'append_block': width: out of range .8, 64.: 2"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "append_block.width=!!uint32 2")
gr_add_failing_graph_test(
  graph_digital_refused_crc_append_width_3
  graphs/crc-settings.yaml
  "block 'append_block': width: out of range .8, 64.: 3"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "append_block.width=!!uint32 3")
gr_add_failing_graph_test(
  graph_digital_refused_crc_append_width_5
  graphs/crc-settings.yaml
  "block 'append_block': width: out of range .8, 64.: 5"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "append_block.width=!!uint32 5")
gr_add_failing_graph_test(
  graph_digital_refused_crc_append_width_6
  graphs/crc-settings.yaml
  "block 'append_block': width: out of range .8, 64.: 6"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "append_block.width=!!uint32 6")
gr_add_failing_graph_test(
  graph_digital_refused_crc_append_width_12
  graphs/crc-settings.yaml
  "block 'append_block': width: not a multiple of 8"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "append_block.width=!!uint32 12")
gr_add_failing_graph_test(
  graph_digital_refused_crc_append_width_65
  graphs/crc-settings.yaml
  "block 'append_block': width: out of range .8, 64.: 65"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "append_block.width=!!uint32 65")
gr_add_failing_graph_test(
  graph_digital_refused_crc_append_width_100
  graphs/crc-settings.yaml
  "block 'append_block': width: out of range .8, 64.: 100"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "append_block.width=!!uint32 100")
gr_add_failing_graph_test(
  graph_digital_refused_crc_append_width_1000
  graphs/crc-settings.yaml
  "block 'append_block': width: out of range .8, 64.: 1000"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "append_block.width=!!uint32 1000")
gr_add_failing_graph_test(
  graph_digital_refused_crc_check_width_0
  graphs/crc-settings.yaml
  "block 'check_block': width: out of range .8, 64.: 0"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "check_block.width=!!uint32 0")
gr_add_failing_graph_test(
  graph_digital_refused_crc_check_width_1
  graphs/crc-settings.yaml
  "block 'check_block': width: out of range .8, 64.: 1"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "check_block.width=!!uint32 1")
gr_add_failing_graph_test(
  graph_digital_refused_crc_check_width_2
  graphs/crc-settings.yaml
  "block 'check_block': width: out of range .8, 64.: 2"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "check_block.width=!!uint32 2")
gr_add_failing_graph_test(
  graph_digital_refused_crc_check_width_3
  graphs/crc-settings.yaml
  "block 'check_block': width: out of range .8, 64.: 3"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "check_block.width=!!uint32 3")
gr_add_failing_graph_test(
  graph_digital_refused_crc_check_width_5
  graphs/crc-settings.yaml
  "block 'check_block': width: out of range .8, 64.: 5"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "check_block.width=!!uint32 5")
gr_add_failing_graph_test(
  graph_digital_refused_crc_check_width_6
  graphs/crc-settings.yaml
  "block 'check_block': width: out of range .8, 64.: 6"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "check_block.width=!!uint32 6")
gr_add_failing_graph_test(
  graph_digital_refused_crc_check_width_12
  graphs/crc-settings.yaml
  "block 'check_block': width: not a multiple of 8"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "check_block.width=!!uint32 12")
gr_add_failing_graph_test(
  graph_digital_refused_crc_check_width_65
  graphs/crc-settings.yaml
  "block 'check_block': width: out of range .8, 64.: 65"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "check_block.width=!!uint32 65")
gr_add_failing_graph_test(
  graph_digital_refused_crc_check_width_100
  graphs/crc-settings.yaml
  "block 'check_block': width: out of range .8, 64.: 100"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "check_block.width=!!uint32 100")
gr_add_failing_graph_test(
  graph_digital_refused_crc_check_width_1000
  graphs/crc-settings.yaml
  "block 'check_block': width: out of range .8, 64.: 1000"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "check_block.width=!!uint32 1000")
gr_add_failing_graph_test(
  graph_digital_refused_crc_append_byte_order
  graphs/crc-settings.yaml
  "block 'append_block': crc_byte_order: not one of: big, little: network"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "append_block.crc_byte_order=network")
gr_add_failing_graph_test(
  graph_digital_refused_crc_check_byte_order
  graphs/crc-settings.yaml
  "block 'check_block': crc_byte_order: not one of: big, little: network"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "check_block.crc_byte_order=network")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_character
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: endDelimiter must be '0' and '1' characters only, got 'O' in \\\"110000O0\\\""
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_extractor.end_delimiter=\"110000O0\"")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_register
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: endDelimiter is 65 bits. the match register is one 64-bit word"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "bit_extractor.end_delimiter=\"00000000000000000000000000000000000000000000000000000000000000000\"")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_whole_items
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: endDelimiter is 7 bits, which is not a whole number of 8-bit items"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_extractor.end_delimiter=\"1100000\"")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_bits_per_item
  graphs/delimiter-extractor-settings.yaml
  "bits_per_item: out of range .1, 8.: 9"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_extractor.bits_per_item=!!uint32 9")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_frame_open
  graphs/delimiter-extractor-settings.yaml
  "frame_open: not one of: delimiter, start, immediate: whenever"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "bit_extractor.end_delimiter=\"11000000\""
  "bit_extractor.frame_open=whenever")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_start_missing
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: frameOpen 'start' needs a startDelimiter"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "bit_extractor.end_delimiter=\"11000000\""
  "bit_extractor.frame_open=start")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_transparency
  graphs/delimiter-extractor-settings.yaml
  "transparency: not one of: none, bit_stuffing, byte_escape: magic"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "bit_extractor.end_delimiter=\"11000000\""
  "bit_extractor.transparency=magic")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_stuffing_bytes
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: bit stuffing is a bit-level code and needs bitsPerItem 1, got 8"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "bit_extractor.transparency=bit_stuffing"
  "bit_extractor.bits_per_item=!!uint32 8")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_escape_bits
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: byte escaping needs a byte, so bitsPerItem must be 8, got 1"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "bit_extractor.end_delimiter=\"11000000\""
  "bit_extractor.transparency=byte_escape")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_stuff_after_one
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: stuffAfterOnes must be in .2, 62., got 1"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "bit_extractor.transparency=bit_stuffing"
  "bit_extractor.stuff_after_ones=!!uint32 1")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_abort_early
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: abortOnes 5 must exceed stuffAfterOnes 5"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "bit_extractor.transparency=bit_stuffing"
  "bit_extractor.abort_ones=!!uint32 5")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_escape_map_odd
  graphs/delimiter-extractor-settings.yaml
  "escape_map: odd length"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_extractor.transparency=byte_escape"
  "byte_extractor.escape_item=!!uint32 219"
  "byte_extractor.escape_map=!!uint32 [220]")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_escape_map_repeat
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: the escape map lists the escaped value 220 twice"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_extractor.transparency=byte_escape"
  "byte_extractor.escape_item=!!uint32 219"
  "byte_extractor.escape_map=!!uint32 [220, 192, 220, 219]")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_escape_item_wide
  graphs/delimiter-extractor-settings.yaml
  "escape_item: out of range .-inf, 255.: 300"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_extractor.transparency=byte_escape"
  "byte_extractor.escape_item=!!uint32 300")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_floor_zero
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: minPayloadItems must be at least 1"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_extractor.min_payload_items=!!uint32 0")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_floor_above
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: minPayloadItems 5 exceeds maxPayloadItems 4"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_extractor.max_payload_items=!!uint32 4"
  "byte_extractor.min_payload_items=!!uint32 5")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_bound_extent
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: maxPayloadItems is 2147483648. a record states its extent as a signed 32-bit count"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_extractor.max_payload_items=!!uint32 2147483648")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_pack_wide
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: packBits must be 0, for no packing, or in .1, 8., got 9"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "bit_extractor.payload_pack_bits=!!uint32 9")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_pack_bytes
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: the pack stage assembles bits into items and needs bitsPerItem 1, got 8"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_extractor.payload_pack_bits=!!uint32 8")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_destuffing
  graphs/delimiter-extractor-settings.yaml
  "gr::digital::configureDelimiter: coded data may carry runs of up to 5 consecutive ones and \\\"0111110\\\" carries at most 5"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "bit_extractor.end_delimiter=\"0111110\""
  "bit_extractor.transparency=bit_stuffing")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_soft_bytes
  graphs/delimiter-extractor-settings.yaml
  "bits_per_item: not 1 on a floating-point stream: 8"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "float_extractor.end_delimiter=\"11000000\""
  "float_extractor.bits_per_item=!!uint32 8")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_soft_pack
  graphs/delimiter-extractor-settings.yaml
  "payload_pack_bits: not 0 on a floating-point stream: 8"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "float_extractor.payload_pack_bits=!!uint32 8")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_required_both
  graphs/delimiter-extractor-settings.yaml
  "DelimiterExtractor[^\n]*': start refused: end_delimiter: required"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "bit_extractor.end_delimiter=\"\""
  "bit_extractor.max_payload_items=!!uint32 0")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_required_bound
  graphs/delimiter-extractor-settings.yaml
  "block 'byte_extractor': max_payload_items: required"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_extractor.max_payload_items=!!uint32 0")
gr_add_failing_graph_test(
  graph_digital_refused_extractor_required_delimiter
  graphs/delimiter-extractor-settings.yaml
  "DelimiterExtractor[^\n]*': start refused: end_delimiter: required"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "bit_extractor.end_delimiter=\"\"")
gr_add_failing_graph_test(
  graph_digital_refused_framer_introducer_unmapped
  graphs/delimiter-framer-settings.yaml
  "gr::digital::framerConfigure: the escape introducer is 219, which the escape map does not list as an original value"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "slip_framer.escape_map=!!uint32 [220, 192]")
gr_add_failing_graph_test(
  graph_digital_refused_framer_delimiter_unmapped
  graphs/delimiter-framer-settings.yaml
  "gr::digital::framerConfigure: an item of the end delimiter is 192, which the escape map does not list as an original value"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "slip_framer.escape_map=!!uint32 [221, 219]")
gr_add_failing_graph_test(
  graph_digital_refused_framer_pack_bytes
  graphs/delimiter-framer-settings.yaml
  "gr::digital::configureDelimiter: the pack stage assembles bits into items and needs bitsPerItem 1, got 8"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "slip_framer.payload_pack_bits=!!uint32 8")
gr_add_failing_graph_test(
  graph_digital_refused_framer_stuff_after_one
  graphs/delimiter-framer-settings.yaml
  "gr::digital::configureDelimiter: stuffAfterOnes must be in .2, 62., got 1"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "stuffed_framer.stuff_after_ones=!!uint32 1")
gr_add_failing_graph_test(
  graph_digital_refused_framer_destuffing
  graphs/delimiter-framer-settings.yaml
  "gr::digital::configureDelimiter: coded data may carry runs of up to 5 consecutive ones and \\\"0111110\\\" carries at most 5"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "stuffed_framer.end_delimiter=\"0111110\"")
gr_add_failing_graph_test(
  graph_digital_refused_framer_required_both
  graphs/delimiter-framer-settings.yaml
  "DelimiterFramer[^\n]*': start refused: end_delimiter: required"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_framer.end_delimiter=\"\""
  "byte_framer.bits_per_item=!!uint32 1"
  "byte_framer.max_payload_items=!!uint32 0")
gr_add_failing_graph_test(
  graph_digital_refused_framer_required_bound
  graphs/delimiter-framer-settings.yaml
  "block 'byte_framer': max_payload_items: required"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_framer.max_payload_items=!!uint32 0")
gr_add_failing_graph_test(
  graph_digital_refused_framer_required_delimiter
  graphs/delimiter-framer-settings.yaml
  "DelimiterFramer[^\n]*': start refused: end_delimiter: required"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_framer.end_delimiter=\"\""
  "byte_framer.bits_per_item=!!uint32 1")
gr_add_failing_graph_test(
  graph_digital_refused_slicer_labels
  graphs/pam-settings.yaml
  "block 'slicer_block': labels: not of length n_levels"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "slicer_block.labels=!!uint32 [0, 1]")
gr_add_failing_graph_test(
  graph_digital_refused_slicer_odd_levels
  graphs/pam-settings.yaml
  "block 'slicer_block': n_levels: not even"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "slicer_block.n_levels=!!uint32 3"
  "slicer_block.labels=!!uint32 [0, 1, 2]")
gr_add_failing_graph_test(
  graph_digital_refused_tracker_odd_levels
  graphs/pam-settings.yaml
  "block 'tracker_block': n_levels: not even"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "tracker_block.n_levels=!!uint32 3")

# A record the block refuses, on the block's reason.
gr_add_failing_graph_test(
  graph_digital_refused_crc_multi_signal
  graphs/crc-multi-signal.yaml
  "CrcAppend[^\n]* reports an error on 'processBulk': a CRC covers one flat byte array. this DataSet carries 2 signals"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>)

# The line a block prints at stop, for the counts no output record carries.
gr_digital_graph_test(
  graph_digital_counters_overrun
  graphs/delimiter-extractor-refusals.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'overrun_extractor': frames emitted: 1, overrun frames: 1,")
gr_digital_graph_test(
  graph_digital_counters_survive
  graphs/delimiter-extractor-refusals.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'survive_extractor': frames emitted: 1, overrun frames: 100,")
gr_digital_graph_test(
  graph_digital_counters_undersize
  graphs/delimiter-extractor-refusals.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'undersize_extractor': undersize frames: 1(\n|, items)")
gr_digital_graph_test(
  graph_digital_counters_idle
  graphs/delimiter-extractor-refusals.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'idle_extractor': frames emitted: 1, idle delimiters: 1")
gr_digital_graph_test(
  graph_digital_counters_unaligned
  graphs/delimiter-extractor-refusals.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'unaligned_extractor': unaligned frames: 1,")
gr_digital_graph_test(
  graph_digital_counters_abort
  graphs/delimiter-extractor-recovery.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'abort_extractor': frames emitted: 1, aborts: 1,")
gr_digital_graph_test(
  graph_digital_counters_patient
  graphs/delimiter-extractor-recovery.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'patient_extractor': frames emitted: 2, items discarded")
gr_digital_graph_test(
  graph_digital_counters_restart
  graphs/delimiter-extractor-recovery.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'restart_extractor': frames emitted: 1, restarts: 1,")
gr_digital_graph_test(
  graph_digital_counters_detector
  graphs/delimiter-extractor-triggers.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'detector_extractor': frames emitted: 2, trigger resets: 1,")
gr_digital_graph_test(
  graph_digital_counters_mid_frame
  graphs/delimiter-extractor-triggers.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'mid_frame_extractor': frames emitted: 1, trigger resets: 1,")
gr_digital_graph_test(
  graph_digital_counters_passive
  graphs/delimiter-extractor-triggers.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'passive_extractor': frames emitted: 2, items discarded")
gr_digital_graph_test(
  graph_digital_counters_interior
  graphs/delimiter-extractor-events.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'interior_extractor': [^\n]*, tags outside frames: 1, tags on removed items: 1"
)
gr_digital_graph_test(
  graph_digital_counters_edge
  graphs/delimiter-extractor-events.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterExtractor 'edge_extractor': [^\n]*, dropped timing events: 1")
gr_digital_graph_test(
  graph_digital_counters_hdlc
  graphs/delimiter-framer-hdlc.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterFramer 'hdlc_framer': records framed: 1, items emitted: 34, stuffed bits: 2\n")
gr_digital_graph_test(
  graph_digital_counters_drops
  graphs/delimiter-framer-records.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterFramer 'drops_framer': records framed: 2, items emitted: 8, records refused: 2")
gr_digital_graph_test(
  graph_digital_counters_forgery
  graphs/delimiter-framer-records.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterFramer 'forgery_framer': records framed: 1, items emitted: 7, forged delimiters: 2")
gr_digital_graph_test(
  graph_digital_counters_metadata
  graphs/delimiter-framer-records.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::DelimiterFramer 'metadata_framer': records framed: 3, items emitted: 13, escaped items: 2")

# The graph cases of the differential coding blocks.
gr_digital_graph_test(graph_digital_differential_round_trip graphs/differential-round-trip.yaml)
gr_digital_graph_test(graph_digital_differential_wide graphs/differential-wide.yaml)
gr_digital_graph_test(graph_digital_differential_binary graphs/differential-binary.yaml)
gr_digital_graph_test(graph_digital_differential_phasor graphs/differential-phasor.yaml)
gr_digital_graph_test(graph_digital_differential_tags graphs/differential-tags.yaml)
gr_digital_graph_test(graph_digital_differential_settings graphs/differential-settings.yaml)
gr_digital_graph_test(
  graph_digital_accepted_differential_encoder_byte
  graphs/differential-settings.yaml
  SET
  "encoder_block.modulus=!!uint32 256")
gr_digital_graph_test(
  graph_digital_accepted_differential_wide_encoder_whole
  graphs/differential-settings.yaml
  SET
  "wide_encoder_block.modulus=!!uint32 65536")
gr_add_failing_graph_test(
  graph_digital_refused_differential_encoder_zero
  graphs/differential-settings.yaml
  "block 'encoder_block': modulus: out of range .2, 256.: 0"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "encoder_block.modulus=!!uint32 0")
gr_add_failing_graph_test(
  graph_digital_refused_differential_encoder_one
  graphs/differential-settings.yaml
  "block 'encoder_block': modulus: out of range .2, 256.: 1"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "encoder_block.modulus=!!uint32 1")
gr_add_failing_graph_test(
  graph_digital_refused_differential_decoder_zero
  graphs/differential-settings.yaml
  "block 'decoder_block': modulus: out of range .2, 256.: 0"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "decoder_block.modulus=!!uint32 0")
gr_add_failing_graph_test(
  graph_digital_refused_differential_encoder_wide
  graphs/differential-settings.yaml
  "block 'encoder_block': modulus: out of range .2, 256.: 257"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "encoder_block.modulus=!!uint32 257")
gr_add_failing_graph_test(
  graph_digital_refused_differential_decoder_wide
  graphs/differential-settings.yaml
  "block 'decoder_block': modulus: out of range .2, 256.: 512"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "decoder_block.modulus=!!uint32 512")
gr_add_failing_graph_test(
  graph_digital_refused_differential_wide_encoder_wide
  graphs/differential-settings.yaml
  "block 'wide_encoder_block': modulus: out of range .2, 65536.: 65537"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "wide_encoder_block.modulus=!!uint32 65537")
gr_add_failing_graph_test(
  graph_digital_refused_differential_encoder_state
  graphs/differential-settings.yaml
  "block 'encoder_block': initial_state: not below modulus: 5"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "encoder_block.initial_state=!!uint32 5")
gr_add_failing_graph_test(
  graph_digital_refused_differential_decoder_state
  graphs/differential-settings.yaml
  "block 'decoder_block': initial_state: not below modulus: 9"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "decoder_block.initial_state=!!uint32 9")
gr_add_failing_graph_test(
  graph_digital_refused_differential_encoder_nrzi
  graphs/differential-settings.yaml
  "block 'encoder_block': coding: nrzi without modulus 2"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "encoder_block.coding=nrzi")
gr_add_failing_graph_test(
  graph_digital_refused_differential_decoder_nrzi
  graphs/differential-settings.yaml
  "block 'decoder_block': coding: nrzi without modulus 2"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "decoder_block.coding=nrzi")
gr_add_failing_graph_test(
  graph_digital_refused_differential_encoder_coding
  graphs/differential-settings.yaml
  "block 'encoder_block': coding: not one of: differential, nrzi: manchester"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "encoder_block.coding=manchester")

# The graph cases of the scramblers.
gr_digital_graph_test(graph_digital_scrambler_ccsds graphs/scrambler-ccsds.yaml)
gr_digital_graph_test(graph_digital_scrambler_additive_resets graphs/scrambler-additive-resets.yaml)
gr_digital_graph_test(graph_digital_scrambler_additive_stream graphs/scrambler-additive-stream.yaml)
gr_digital_graph_test(graph_digital_scrambler_multiplicative graphs/scrambler-multiplicative.yaml)
gr_digital_graph_test(graph_digital_scrambler_self_sync graphs/scrambler-self-sync.yaml)
gr_digital_graph_test(graph_digital_scrambler_descrambler_resets graphs/scrambler-descrambler-resets.yaml)
gr_digital_graph_test(graph_digital_scrambler_family graphs/scrambler-family.yaml)
gr_digital_graph_test(graph_digital_scrambler_profiles graphs/scrambler-profiles.yaml)
gr_digital_graph_test(graph_digital_scrambler_sequence graphs/scrambler-sequence.yaml)
gr_digital_graph_test(graph_digital_scrambler_forced graphs/scrambler-forced.yaml)
gr_digital_graph_test(graph_digital_scrambler_records graphs/scrambler-records.yaml)
gr_digital_graph_test(graph_digital_scrambler_settings graphs/scrambler-settings.yaml)
gr_digital_graph_test(
  graph_digital_accepted_scrambler_bits_one_lsb_first
  graphs/scrambler-settings.yaml
  SET
  "additive_block.bits_per_item=!!uint32 1"
  "additive_block.bit_order=lsb_first")
gr_digital_graph_test(
  graph_digital_accepted_scrambler_profile_si4463
  graphs/scrambler-settings.yaml
  SET
  "additive_block.profile=si4463"
  "additive_block.taps=\"\""
  "additive_block.seed=\"\"")
gr_digital_graph_test(
  graph_digital_accepted_scrambler_sequence_covered
  graphs/scrambler-settings.yaml
  SET
  "sequence_block.reset_period=!!uint32 4")
gr_digital_graph_test(
  graph_digital_accepted_scrambler_sequence_repeated
  graphs/scrambler-settings.yaml
  SET
  "sequence_block.reset_period=!!uint32 8"
  "sequence_block.sequence_repeat=true")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_no_generator
  graphs/scrambler-settings.yaml
  "AdditiveScrambler[^\n]*': start refused: taps: required"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.taps=\"\""
  "additive_block.seed=\"\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_no_seed
  graphs/scrambler-settings.yaml
  "block 'additive_block': seed: required"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.seed=\"\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_taps_zero
  graphs/scrambler-settings.yaml
  "block 'additive_block': taps: delay out of range .1, 64."
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.taps=\"1,0,5\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_taps_above
  graphs/scrambler-settings.yaml
  "block 'additive_block': taps: delay out of range .1, 64."
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.taps=\"1,65\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_taps_repeated
  graphs/scrambler-settings.yaml
  "block 'additive_block': taps: delay repeated"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.taps=\"3,3\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_taps_stray
  graphs/scrambler-settings.yaml
  "block 'additive_block': taps: not a comma-separated list of delays"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.taps=\"1,3:5\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_seed_short
  graphs/scrambler-settings.yaml
  "block 'additive_block': seed: length differs from the largest tap"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.seed=\"1111\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_seed_digit
  graphs/scrambler-settings.yaml
  "block 'additive_block': seed: not only 0s and 1s"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.seed=\"11112111\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_seed_zeros
  graphs/scrambler-settings.yaml
  "block 'additive_block': seed: no 1"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.seed=\"00000000\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_bits_zero
  graphs/scrambler-settings.yaml
  "block 'additive_block': bits_per_item: out of range .1, 8.: 0"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.bits_per_item=!!uint32 0")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_bits_nine
  graphs/scrambler-settings.yaml
  "block 'additive_block': bits_per_item: out of range .1, 8.: 9"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.bits_per_item=!!uint32 9")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_profile_taps
  graphs/scrambler-settings.yaml
  "block 'additive_block': taps: incompatible with profile"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.profile=ccsds131"
  "additive_block.taps=\"4,7\""
  "additive_block.seed=\"\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_profile_seed
  graphs/scrambler-settings.yaml
  "block 'additive_block': seed: incompatible with profile"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.profile=ccsds131"
  "additive_block.taps=\"\""
  "additive_block.seed=\"00001111\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_profile_sequence
  graphs/scrambler-settings.yaml
  "block 'additive_block': sequence: incompatible with profile"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.profile=ccsds131"
  "additive_block.taps=\"\""
  "additive_block.seed=\"\""
  "additive_block.sequence=\"FF E1\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_taps_sequence
  graphs/scrambler-settings.yaml
  "block 'additive_block': sequence: incompatible with taps"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.sequence=\"FF E1\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_profile_unknown
  graphs/scrambler-settings.yaml
  "block 'additive_block': profile: not one of: none, ccsds131, ccsds131_17, pn9, si4463: ccsds132"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.profile=ccsds132"
  "additive_block.taps=\"\""
  "additive_block.seed=\"\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_additive_g3ruh
  graphs/scrambler-settings.yaml
  "block 'additive_block': profile: not one of: none, ccsds131, ccsds131_17, pn9, si4463: g3ruh"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "additive_block.profile=g3ruh"
  "additive_block.taps=\"\""
  "additive_block.seed=\"\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_multiplicative_ccsds131
  graphs/scrambler-settings.yaml
  "block 'scrambler_block': profile: not one of: none, g3ruh: ccsds131"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "scrambler_block.profile=ccsds131"
  "scrambler_block.taps=\"\""
  "scrambler_block.seed=\"\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_multiplicative_pn9
  graphs/scrambler-settings.yaml
  "block 'scrambler_block': profile: not one of: none, g3ruh: pn9"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "scrambler_block.profile=pn9"
  "scrambler_block.taps=\"\""
  "scrambler_block.seed=\"\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_descrambler_ccsds131
  graphs/scrambler-settings.yaml
  "block 'descrambler_block': profile: not one of: none, g3ruh: ccsds131"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "descrambler_block.profile=ccsds131"
  "descrambler_block.taps=\"\""
  "descrambler_block.seed=\"\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_descrambler_pn9
  graphs/scrambler-settings.yaml
  "block 'descrambler_block': profile: not one of: none, g3ruh: pn9"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "descrambler_block.profile=pn9"
  "descrambler_block.taps=\"\""
  "descrambler_block.seed=\"\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_multiplicative_seed
  graphs/scrambler-settings.yaml
  "block 'scrambler_block': seed: length differs from the largest tap"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "scrambler_block.taps=\"18,23\""
  "scrambler_block.seed=\"101\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_sequence_overrun
  graphs/scrambler-settings.yaml
  "block 'sequence_block': reset_period: not 0 and above the 4 items in the sequence while sequence_repeat is false: 8"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "sequence_block.reset_period=!!uint32 8")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_sequence_odd
  graphs/scrambler-settings.yaml
  "block 'sequence_block': sequence: odd number of digits"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "sequence_block.sequence=\"FF E\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_sequence_digit
  graphs/scrambler-settings.yaml
  "block 'sequence_block': sequence: not hexadecimal"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "sequence_block.sequence=\"FF G1\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_monitor_disabled
  graphs/scrambler-settings.yaml
  "block 'scrambler_block': monitor_delays: gr::digital::configureMonitor: monitorDelays describes a disabled mechanism when forceAfter is zero, got '1,2'"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "scrambler_block.monitor_delays=\"1,2\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_monitor_missing
  graphs/scrambler-settings.yaml
  "block 'scrambler_block': monitor_delays: gr::digital::tapsFromDelayList: not a comma-separated list of delays, got ''"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "scrambler_block.force_transition_after=!!uint32 8")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_force_one
  graphs/scrambler-settings.yaml
  "block 'scrambler_block': force_transition_after: gr::digital::configureMonitor: forceAfter must be zero or in .2, 4096., got 1"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "scrambler_block.force_transition_after=!!uint32 1"
  "scrambler_block.monitor_delays=\"1,2\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_monitor_three
  graphs/scrambler-settings.yaml
  "block 'scrambler_block': monitor_delays: gr::digital::configureMonitor: monitorDelays must name exactly two distinct delays, got '1,2,3'"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "scrambler_block.force_transition_after=!!uint32 8"
  "scrambler_block.monitor_delays=\"1,2,3\"")
gr_add_failing_graph_test(
  graph_digital_refused_scrambler_monitor_one
  graphs/scrambler-settings.yaml
  "block 'scrambler_block': monitor_delays: gr::digital::configureMonitor: monitorDelays must name exactly two distinct delays, got '2'"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "scrambler_block.force_transition_after=!!uint32 8"
  "scrambler_block.monitor_delays=\"2\"")
gr_digital_graph_test(
  graph_digital_counters_scrambler_unscrambled
  graphs/scrambler-sequence.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::AdditiveScrambler 'once_scrambler': 7 item.s. past the end of the explicit sequence left unscrambled"
)
gr_digital_graph_test(
  graph_digital_counters_scrambler_fired_scrambler
  graphs/scrambler-forced.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::MultiplicativeScrambler 'running_scrambler': the forcing term fired 5 time.s.")
gr_digital_graph_test(
  graph_digital_counters_scrambler_fired_descrambler
  graphs/scrambler-forced.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::MultiplicativeDescrambler 'running_descrambler': the forcing term fired 5 time.s.")

# The graph cases of AccessCodeCorrelator.
gr_digital_graph_test(graph_digital_access_code_detection graphs/access-code-detection.yaml)
gr_digital_graph_test(graph_digital_access_code_errors graphs/access-code-errors.yaml)
gr_digital_graph_test(graph_digital_access_code_warmup graphs/access-code-warmup.yaml)
gr_digital_graph_test(graph_digital_access_code_tags graphs/access-code-tags.yaml)
gr_digital_graph_test(graph_digital_access_code_framing graphs/access-code-framing.yaml)
gr_digital_graph_test(graph_digital_access_code_strided graphs/access-code-strided.yaml)
gr_digital_graph_test(graph_digital_access_code_settings graphs/access-code-settings.yaml)
gr_digital_graph_test(
  graph_digital_accepted_access_code_one_limb
  graphs/access-code-settings.yaml
  SET
  "byte_correlator.access_code=\"1111111111111111111111111111111111111111111111111111111111111111\""
  "byte_correlator.max_errors=!!uint32 64")
gr_digital_graph_test(
  graph_digital_accepted_access_code_two_limbs
  graphs/access-code-settings.yaml
  SET
  "byte_correlator.access_code=\"11111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111\""
  "byte_correlator.max_errors=!!uint32 128")
gr_digital_graph_test(
  graph_digital_accepted_access_code_stride_cap
  graphs/access-code-settings.yaml
  SET
  "byte_correlator.code_stride=!!uint32 4096")
gr_digital_graph_test(
  graph_digital_accepted_access_code_strided_limbs
  graphs/access-code-settings.yaml
  SET
  "byte_correlator.access_code=\"11111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111\""
  "byte_correlator.code_stride=!!uint32 80")
gr_digital_graph_test(
  graph_digital_accepted_access_code_soft_strided
  graphs/access-code-settings.yaml
  SET
  "soft_correlator.code_stride=!!uint32 80"
  "soft_correlator.tag_at=code_start")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_empty
  graphs/access-code-settings.yaml
  "AccessCodeCorrelator[^\n]*': start refused: access_code: required"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.access_code=\"\"")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_long
  graphs/access-code-settings.yaml
  "block 'byte_correlator': access_code: above 128 bits"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.access_code=\"111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111\""
)
gr_add_failing_graph_test(
  graph_digital_refused_access_code_bound
  graphs/access-code-settings.yaml
  "block 'byte_correlator': max_errors: above the symbols in access_code: 5"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.access_code=\"1011\""
  "byte_correlator.max_errors=!!uint32 5")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_space
  graphs/access-code-settings.yaml
  "block 'byte_correlator': access_code: not only 0s and 1s"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.access_code=\"10 11\"")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_digit
  graphs/access-code-settings.yaml
  "block 'byte_correlator': access_code: not only 0s and 1s"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.access_code=\"1012\"")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_width_zero
  graphs/access-code-settings.yaml
  "block 'byte_correlator': bits_per_item: out of range .1, 8.: 0"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.access_code=\"1010\""
  "byte_correlator.bits_per_item=!!uint32 0")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_width_nine
  graphs/access-code-settings.yaml
  "block 'byte_correlator': bits_per_item: out of range .1, 8.: 9"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.access_code=\"111111111111111111\""
  "byte_correlator.bits_per_item=!!uint32 9")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_whole_symbols
  graphs/access-code-settings.yaml
  "block 'byte_correlator': access_code: not a multiple of bits_per_item"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.access_code=\"10101\""
  "byte_correlator.bits_per_item=!!uint32 2")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_symbol_bound
  graphs/access-code-settings.yaml
  "block 'byte_correlator': max_errors: above the symbols in access_code: 3"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.access_code=\"1010\""
  "byte_correlator.bits_per_item=!!uint32 2"
  "byte_correlator.max_errors=!!uint32 3")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_soft_width
  graphs/access-code-settings.yaml
  "block 'soft_correlator': bits_per_item: not 1 on a floating-point stream: 2"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "soft_correlator.access_code=\"1010\""
  "soft_correlator.bits_per_item=!!uint32 2")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_stride_zero
  graphs/access-code-settings.yaml
  "block 'byte_correlator': code_stride: out of range .1, 4096.: 0"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.code_stride=!!uint32 0")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_stride_above
  graphs/access-code-settings.yaml
  "block 'byte_correlator': code_stride: out of range .1, 4096.: 4097"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.code_stride=!!uint32 4097")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_tag_at
  graphs/access-code-settings.yaml
  "block 'byte_correlator': tag_at: not one of: payload_start, code_start: frame_start"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.tag_at=frame_start")
gr_add_failing_graph_test(
  graph_digital_refused_access_code_strided_long
  graphs/access-code-settings.yaml
  "block 'byte_correlator': access_code: above 128 bits"
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "byte_correlator.access_code=\"111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111111\""
  "byte_correlator.code_stride=!!uint32 80")
gr_add_failing_graph_test(
  graph_digital_refused_constellation_arity
  graphs/constellation-chain.yaml
  "block 'qam_decoder': arity: "
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "qam_decoder.arity=!!uint32 32")
gr_add_failing_graph_test(
  graph_digital_refused_constellation_points
  graphs/constellation-chain.yaml
  "block 'turned_decoder': points: "
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "turned_decoder.points=!!float32 [1.0]")
gr_add_failing_graph_test(
  graph_digital_refused_constellation_phase_offset
  graphs/constellation-chain.yaml
  "block 'psk_decoder': phase_offset: "
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "psk_decoder.phase_offset=!!float32 .nan")
string(
  REPEAT
  "0, "
  256
  _zeros)
gr_add_failing_graph_test(
  graph_digital_refused_symbol_map_long
  graphs/constellation-chain.yaml
  "block 'map_block': map: "
  PLUGIN_DIRS
  $<TARGET_FILE_DIR:GrDigitalBlocksShared>
  SET
  "map_block.map=!!uint8 [${_zeros}0]")
gr_digital_graph_test(
  graph_digital_counters_access_code_strided_4_3
  graphs/access-code-strided.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::AccessCodeCorrelator 'strided_4_3_correlator': 1 detection.s.")
gr_digital_graph_test(
  graph_digital_counters_access_code_strided_8_5
  graphs/access-code-strided.yaml
  PASS_REGULAR_EXPRESSION
  "gr::blocks::digital::AccessCodeCorrelator 'strided_8_5_correlator': 1 detection.s.")
