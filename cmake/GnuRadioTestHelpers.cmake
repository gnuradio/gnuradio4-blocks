# Test translation units are dominated by the Block/Graph/Scheduler closure that the module object libraries already
# precompile. A precompiled header takes roughly as long to build as it saves across a handful of translation units, so
# one header per test target, and even one per test directory, would largely pay for itself and no more. The test tier
# shares a single header instead, held by an anchor target that carries the compile options add_ut_test gives its tests.
option(GR_QA_PCH "Share one precompiled header across the test executables" ON)

# The compile option add_ut_test gives a test target for GR_QA_OPTIMIZATION_LEVEL. gr_pin_test_optimization removes this
# exact item to leave a target at the build type's own level.
set(GR_QA_OPTIMIZATION_OPTION "$<$<NOT:$<CONFIG:Debug>>:${GR_QA_OPTIMIZATION_LEVEL}>")

# Builds the anchor target that owns the shared precompiled header. It compiles one trivial translation unit, so the
# header is its only real output. Its options mirror what add_ut_test gives a test target, because GCC refuses a
# precompiled header built under different settings -- the optimization level among them -- and CMake pairs the header
# with -Winvalid-pch, so under -Werror the refusal stops the build.
#
# The anchor is an executable rather than an object library for the same reason: under CMAKE_POSITION_INDEPENDENT_CODE
# CMake gives a library -fPIC and an executable -fPIE, and the tests reading this header are executables. It is left out
# of the default targets, so the link its main() allows is one nothing normally asks for.
function(gr_qa_add_pch_anchor ANCHOR)
  set(_stub "${CMAKE_CURRENT_BINARY_DIR}/${ANCHOR}.cpp")
  file(
    CONFIGURE
    OUTPUT
    "${_stub}"
    CONTENT
    "// Anchor for the shared test precompiled header; the header is the point, not this unit.\nint main() { return 0; }\n"
  )
  add_executable(${ANCHOR} EXCLUDE_FROM_ALL "${_stub}")
  if(GR_QA_OPTIMIZATION_LEVEL)
    set_target_properties(${ANCHOR} PROPERTIES GR_QA_REDUCED_OPTIMIZATION ON)
    target_compile_options(${ANCHOR} PRIVATE ${GR_QA_OPTIMIZATION_OPTION})
  endif()
  set_target_properties(${ANCHOR} PROPERTIES GR_QA_SHARED_PCH ON)
  if(CMAKE_GENERATOR MATCHES "Ninja")
    set_property(TARGET ${ANCHOR} PROPERTY JOB_POOL_COMPILE gr4_heavy_compile)
  endif()
  target_include_directories(${ANCHOR} PRIVATE ${CMAKE_BINARY_DIR}/include ${CMAKE_CURRENT_FUNCTION_LIST_DIR})
  target_link_libraries(
    ${ANCHOR}
    PRIVATE gnuradio-options
            gnuradio-core
            gnuradio-blocklib-core
            ut
            ${GR_TEST_HELPER_LIBRARIES})
  gnuradio4_precompile_headers(${ANCHOR})
endfunction()

if(GR_QA_PCH AND NOT CMAKE_DISABLE_PRECOMPILE_HEADERS)
  gr_qa_add_pch_anchor(gr_qa_pch)
endif()

# Options that only say how a precompiled header is produced. The anchor carries them because it is the target the
# header is built on; a test reusing that header must not be refused for lacking them.
set(GR_QA_PCH_ONLY_OPTIONS -fpch-instantiate-templates)

# Gives the shared header to the tests of the directory that has just been read, skipping any whose compile options no
# longer match the ones it was built under. A test adjusts its own options after add_ut_test returns, so the check has
# to be deferred to the end of the directory to see them; gr_pin_test_optimization is one such caller and a bare
# target_compile_options is another. The check is worth making rather than leaving to the compiler, because CMake passes
# -Winvalid-pch and this project builds -Werror, so a mismatch stops the build instead of merely compiling slower.
# Options a target inherits from a linked library are not visible here, and would still reach the compiler. The anchor
# and each test given the header carry the GR_QA_SHARED_PCH property, which the warning battery reads.
function(gr_qa_attach_shared_pch)
  get_target_property(_anchorOptions gr_qa_pch COMPILE_OPTIONS)
  list(REMOVE_ITEM _anchorOptions ${GR_QA_PCH_ONLY_OPTIONS})
  get_property(
    _candidates
    DIRECTORY
    PROPERTY GR_QA_PCH_CANDIDATES)
  foreach(_test IN LISTS _candidates)
    get_target_property(_testOptions ${_test} COMPILE_OPTIONS)
    list(REMOVE_ITEM _testOptions ${GR_QA_PCH_ONLY_OPTIONS})
    if("${_testOptions}" STREQUAL "${_anchorOptions}")
      set_target_properties(${_test} PROPERTIES PRECOMPILE_HEADERS_REUSE_FROM gr_qa_pch GR_QA_SHARED_PCH ON)
    endif()
  endforeach()
endfunction()

function(setup_test_no_asan TEST_NAME)
  target_include_directories(${TEST_NAME} PRIVATE ${CMAKE_BINARY_DIR}/include ${CMAKE_CURRENT_BINARY_DIR})
  target_link_libraries(
    ${TEST_NAME}
    PRIVATE gnuradio-options
            gnuradio-core
            gnuradio-blocklib-core
            ut
            ${GR_TEST_HELPER_LIBRARIES})
  if(EMSCRIPTEN)
    # Under node, a program reads Emscripten's own environment by default, not the host's. NODE_HOST_ENV (Emscripten
    # 4.0.21 and later) gives the test the environment ctest sets: DISABLE_SENSITIVE_TESTS and the test's properties.
    target_link_options(${TEST_NAME} PRIVATE -sNODE_HOST_ENV=1)
    # without EXIT_RUNTIME, node keeps a test alive after main returns until its ctest timeout; Boost.UT adds it only
    # when Emscripten configures it, and the gr-deps superbuild configures Boost.UT with the host compiler
    target_link_options(${TEST_NAME} PRIVATE "SHELL:-s EXIT_RUNTIME=1")
  endif()
  if(MSVC)
    # boost.ut nests a lambda per test inside the suite lambda, and /Od gives every local its own slot, so the frames
    # get large. Windows reserves 1 MiB by default where Linux gives 8 MiB -- match Linux.
    target_link_options(${TEST_NAME} PRIVATE /STACK:8388608)
  endif()
  # the target file, not a path built from the binary directory: a multi-config generator puts the executable in a
  # per-configuration subdirectory
  add_test(NAME ${TEST_NAME} COMMAND ${CMAKE_CROSSCOMPILING_EMULATOR} $<TARGET_FILE:${TEST_NAME}>)
  if(WIN32)
    # Windows has no RPATH: the loader finds the DLLs a test links -- core's and this tree's own -- through PATH only.
    # The directories are evaluated at generation time, so links a test adds after this call are covered too.
    set_property(
      TEST ${TEST_NAME}
      APPEND
      PROPERTY ENVIRONMENT_MODIFICATION
               "$<LIST:TRANSFORM,$<TARGET_RUNTIME_DLL_DIRS:${TEST_NAME}>,PREPEND,PATH=path_list_prepend:>")
  endif()
endfunction()

function(setup_test TEST_NAME)
  setup_test_no_asan(${TEST_NAME})
endfunction()

function(add_ut_test TEST_NAME)
  add_executable(${TEST_NAME} ${TEST_NAME}.cpp)
  if(GR_QA_OPTIMIZATION_LEVEL)
    # GCC's null-dereference analysis false-positives in libstdc++'s inlined string code below -O2; the warning battery
    # reads this property.
    set_target_properties(${TEST_NAME} PROPERTIES GR_QA_REDUCED_OPTIMIZATION ON)
    target_compile_options(${TEST_NAME} PRIVATE ${GR_QA_OPTIMIZATION_OPTION})
  endif()
  if(CMAKE_GENERATOR MATCHES "Ninja")
    # Test TUs instantiate whole graphs per file and are the build's memory-heavy class; the width-limited pool keeps
    # their peaks from stacking.
    set_property(TARGET ${TEST_NAME} PROPERTY JOB_POOL_COMPILE gr4_heavy_compile)
  endif()
  if(TARGET gr_qa_pch)
    get_property(
      _candidates
      DIRECTORY
      PROPERTY GR_QA_PCH_CANDIDATES)
    if(NOT _candidates)
      cmake_language(DEFER CALL gr_qa_attach_shared_pch)
    endif()
    set_property(
      DIRECTORY
      APPEND
      PROPERTY GR_QA_PCH_CANDIDATES ${TEST_NAME})
  endif()
  setup_test(${TEST_NAME})
  # appended, so the PATH entries setup_test made for Windows survive
  set_property(
    TEST ${TEST_NAME}
    APPEND
    PROPERTY ENVIRONMENT_MODIFICATION "GNURADIO4_PLUGIN_DIRECTORIES=set:${CMAKE_CURRENT_BINARY_DIR}/plugins")
  target_include_directories(${TEST_NAME} PRIVATE ${CMAKE_CURRENT_FUNCTION_LIST_DIR})
endfunction()

# Pin a test above GR_QA_OPTIMIZATION_LEVEL and restore the diagnostics that only hold at the higher level: the warning
# battery reads GR_QA_REDUCED_OPTIMIZATION to decide whether GCC's null-dereference analysis is trustworthy for this
# target. Pinning also takes the target off the shared precompiled header, which was built at GR_QA_OPTIMIZATION_LEVEL:
# gr_qa_attach_shared_pch sees the changed options and leaves the target parsing the headers, which is cheaper than a
# header of its own for the few tests that pin a level.
#
# LEVEL is a compiler option such as -O2, or BUILD_TYPE for the build type's own level: the target drops
# GR_QA_OPTIMIZATION_LEVEL and adds no level of its own. A cost test of a header-only algorithm pins BUILD_TYPE, so the
# figure it prints describes the algorithm as the build type compiles it; its bound is loose enough to hold at any
# level. A Debug build leaves every pinned test unoptimized.
function(gr_pin_test_optimization TEST_NAME LEVEL)
  if(LEVEL STREQUAL "BUILD_TYPE")
    get_target_property(_options ${TEST_NAME} COMPILE_OPTIONS)
    if(_options)
      list(REMOVE_ITEM _options "${GR_QA_OPTIMIZATION_OPTION}")
      set_target_properties(${TEST_NAME} PROPERTIES COMPILE_OPTIONS "${_options}")
    endif()
  else()
    target_compile_options(${TEST_NAME} PRIVATE $<$<NOT:$<CONFIG:Debug>>:${LEVEL}>)
  endif()
  set_target_properties(${TEST_NAME} PROPERTIES GR_QA_REDUCED_OPTIMIZATION OFF)
endfunction()

# gr_add_graph_test(<name> <graph> [PASS_REGULAR_EXPRESSION <regex>|WILL_FAIL] [PLUGIN_DIRS <dir>...] [SET <entry>...]
# [TIMEOUT <seconds>])
#
# Registers a ctest case that runs the graph file through the rungraph of the core installation. The function looks for
# rungraph in the bin subdirectory of each of the four directories above gnuradio4_DIR, then in the bin directory of
# each CMAKE_PREFIX_PATH entry. The case passes when rungraph exits with 0. With PASS_REGULAR_EXPRESSION, the case
# passes when the output matches the expression instead, for a graph that must end with an error. With WILL_FAIL, the
# case passes when rungraph exits with a nonzero status. ctest ignores the exit status of a case with
# PASS_REGULAR_EXPRESSION. A graph that must end with a given error and a nonzero status takes two cases, one with each
# keyword. The function refuses both keywords in one case. The plugin directories are this build's testing and basic
# plugins and each PLUGIN_DIRS entry, handed over in GNURADIO4_PLUGIN_DIRECTORIES. Each SET entry, in the form key=value
# for a scheduler setting or block.key=value for a block setting, becomes one --set argument. A relative graph path is
# read from the calling directory. The case carries the label `graph`. ctest stops the case after TIMEOUT seconds, 60
# without the keyword. Without rungraph, as with an Emscripten build of core, the function registers no case, and the
# configure prints the directories it searched, once. The installed rungraph carries no run path. The case puts the
# installation's library directory, two levels above gnuradio4_DIR, first in the loader's search path: DYLD_LIBRARY_PATH
# on macOS, LD_LIBRARY_PATH on other Unix systems. On Windows, core installs its libraries in the bin directory beside
# rungraph, where the loader looks first.
function(gr_add_graph_test TEST_NAME GRAPH)
  cmake_parse_arguments(
    PARSE_ARGV
    2
    _graphTest
    "WILL_FAIL"
    "PASS_REGULAR_EXPRESSION;TIMEOUT"
    "PLUGIN_DIRS;SET")
  if(_graphTest_WILL_FAIL AND DEFINED _graphTest_PASS_REGULAR_EXPRESSION)
    message(FATAL_ERROR "gr_add_graph_test(${TEST_NAME}): WILL_FAIL and PASS_REGULAR_EXPRESSION do not combine")
  endif()
  # gnuradio4_DIR is <prefix>/<libdir>/cmake/gnuradio4, and <libdir> has one or two components.
  set(_hints)
  if(gnuradio4_DIR)
    set(_parent "${gnuradio4_DIR}")
    foreach(_level RANGE 1 4)
      get_filename_component(_parent "${_parent}" DIRECTORY)
      list(APPEND _hints "${_parent}/bin")
    endforeach()
  endif()
  foreach(_prefix IN LISTS CMAKE_PREFIX_PATH)
    list(APPEND _hints "${_prefix}/bin")
  endforeach()
  find_program(
    _rungraph rungraph
    HINTS ${_hints}
    NO_DEFAULT_PATH NO_CACHE)
  if(NOT _rungraph)
    get_property(_reported GLOBAL PROPERTY GR_GRAPH_TESTS_SKIP_REPORTED)
    if(NOT _reported)
      list(
        JOIN
        _hints
        ", "
        _searched)
      message(STATUS "gr_add_graph_test: no rungraph in ${_searched}; the graph-file tests are not registered")
      set_property(GLOBAL PROPERTY GR_GRAPH_TESTS_SKIP_REPORTED TRUE)
    endif()
    return()
  endif()
  if(NOT TARGET GrTestingBlocksShared)
    message(FATAL_ERROR "gr_add_graph_test(${TEST_NAME}): the testing plugin GrTestingBlocksShared is not built")
  endif()
  get_filename_component(
    _graphFile
    "${GRAPH}"
    ABSOLUTE
    BASE_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}")
  set(_pluginDirs "$<TARGET_FILE_DIR:GrTestingBlocksShared>" "$<TARGET_FILE_DIR:GrBasicBlocksShared>"
                  ${_graphTest_PLUGIN_DIRS})
  set(_arguments --graph "${_graphFile}")
  foreach(_setting IN LISTS _graphTest_SET)
    list(
      APPEND
      _arguments
      --set
      "${_setting}")
  endforeach()
  # path_list_append joins the directories with ';' on Windows and ':' elsewhere, the separator
  # GNURADIO4_PLUGIN_DIRECTORIES takes on each platform.
  set(_environment "GNURADIO4_PLUGIN_DIRECTORIES=unset:")
  foreach(_dir IN LISTS _pluginDirs)
    list(APPEND _environment "GNURADIO4_PLUGIN_DIRECTORIES=path_list_append:${_dir}")
  endforeach()
  if(gnuradio4_DIR AND NOT WIN32)
    get_filename_component(_libraryDir "${gnuradio4_DIR}/../.." ABSOLUTE)
    if(APPLE)
      list(APPEND _environment "DYLD_LIBRARY_PATH=path_list_prepend:${_libraryDir}")
    else()
      list(APPEND _environment "LD_LIBRARY_PATH=path_list_prepend:${_libraryDir}")
    endif()
  endif()
  set(_timeout 60)
  if(DEFINED _graphTest_TIMEOUT)
    set(_timeout "${_graphTest_TIMEOUT}")
  endif()
  add_test(NAME ${TEST_NAME} COMMAND "${_rungraph}" ${_arguments})
  set_tests_properties(
    ${TEST_NAME}
    PROPERTIES ENVIRONMENT_MODIFICATION
               "${_environment}"
               LABELS
               graph
               TIMEOUT
               "${_timeout}")
  if(DEFINED _graphTest_PASS_REGULAR_EXPRESSION)
    set_tests_properties(${TEST_NAME} PROPERTIES PASS_REGULAR_EXPRESSION "${_graphTest_PASS_REGULAR_EXPRESSION}")
  endif()
  if(_graphTest_WILL_FAIL)
    set_tests_properties(${TEST_NAME} PROPERTIES WILL_FAIL TRUE)
  endif()
endfunction()

# gr_add_failing_graph_test(<name> <graph> <regex> [PLUGIN_DIRS <dir>...] [SET <entry>...] [TIMEOUT <seconds>])
#
# Registers a graph that must end with an error as two gr_add_graph_test cases: <name> passes when the output matches
# the expression, and <name>_exit passes when rungraph exits with a nonzero status. The arguments after the expression
# go to both cases. An argument after the expression must not hold an unbalanced `[`. CMake joins the arguments after it
# into one list item. A `;` splits the expression into two, and output that matches either passes.
function(
  gr_add_failing_graph_test
  TEST_NAME
  GRAPH
  REGEX)
  gr_add_graph_test(
    ${TEST_NAME}
    ${GRAPH}
    PASS_REGULAR_EXPRESSION
    "${REGEX}"
    ${ARGN})
  gr_add_graph_test(
    ${TEST_NAME}_exit
    ${GRAPH}
    WILL_FAIL
    ${ARGN})
endfunction()
