[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Main CI](https://github.com/gnuradio/gnuradio4-blocks/actions/workflows/ci-main.yml/badge.svg?branch=main)](https://github.com/gnuradio/gnuradio4-blocks/actions/workflows/ci-main.yml)
[![SDK Image](https://github.com/gnuradio/gnuradio4-blocks/actions/workflows/sdk-image.yml/badge.svg?branch=main)](https://github.com/gnuradio/gnuradio4-blocks/actions/workflows/sdk-image.yml)

# GNU Radio 4.0 Blocks

`gnuradio4-blocks` provides the standard C++23 block libraries for GNU Radio 4
and the algorithm library they build on. It builds against an installed
[`gnuradio4-core`](https://github.com/gnuradio/gnuradio4-core) SDK and installs
blocks, the algorithm library, public headers, runtime block libraries, and
CMake targets for applications and out-of-tree block projects.

This repository is one part of the split GNU Radio 4 source tree:

- [`gnuradio4-core`](https://github.com/gnuradio/gnuradio4-core): runtime,
  scheduler, graph and block model, plugin support, and block-development SDK
- `gnuradio4-blocks`: the algorithm library under `library/`, and the standard
  blocks under `blocks/`, built on core and the library

`library/` holds the reusable signal-processing code that blocks share. It
depends on core alone and never on `blocks/`; see `library/README.md`.

## What's Included?

The default build contains:

- basic signal, function, and clock sources; converters; selectors; triggers;
  synchronization, data sinks, and stream-to-data-set blocks
- arithmetic, expression-evaluation, complex rotator
- FIR, IIR, Savitzky-Golay, and SVD filters, plus frequency estimation and
  decimation
- FFT blocks and benchmarks
- File I/O sources and sinks
- HTTP source and sink blocks
- common device utilities and testing, monitoring, delay, and null-source blocks

Audio source/sink blocks and SDR support through SoapySDR are available as
opt-in block modules. The tree also contains an Emscripten example for the
audio blocks, built when the audio module and the Emscripten toolchain are
enabled.

## Building

The project requires CMake 3.27 or newer, a C++23 compiler, and compatible
installations of the `gnuradio4` and `GnuRadioBlockLib` CMake packages, both
installed by core.

For the declaration catalog, use [Core #291](https://github.com/gnuradio/gnuradio4-core/pull/291)
with plugin ABI 20. Build all plugins against that SDK, including those on
the existing search path. Install this tree into a fresh prefix with Core.
Blocks ships its own algorithm headers under `library/`. The archived
`gnuradio4-library` package can overwrite those headers in a shared prefix.

Trigger names now match in full. For a filter such as `door/room10`, emit
`door/room10` as the trigger name. A separate context no longer qualifies
the name `door`.

Third-party dependencies are located with `find_package` and never downloaded
by this build. They are:

| Package      | Minimum | Needed for                                                      |
| ------------ | ------- | --------------------------------------------------------------- |
| `magic_enum` | 0.9.3   | always                                                          |
| `vir-simd`   | 0.4.4   | always                                                          |
| `ut`         | 2.3.1   | `ENABLE_TESTING` or `ENABLE_EXAMPLES` (Boost.UT)                |
| `httplib`    | 0.18.1  | `ENABLE_TESTING`, except under Emscripten                       |
| `SoapySDR`   | 0.8     | the SoapySDR blocks of `GR4_ENABLE_SDR`                         |
| `cppzmq`     | 4.7     | `GR4_ENABLE_ZEROMQ`; the ZMQ transports of `GR4_ENABLE_NETWORK` |
| `libsoundio` | 2.0     | `GR4_ENABLE_AUDIO`, except under Emscripten                     |
| `Python3`    | 3.12    | `GR4_ENABLE_PYTHON`, with NumPy                                 |

cppzmq's package finds libzmq itself. libsoundio ships no package of its own,
so `cmake/Findlibsoundio.cmake` first takes the one gr-deps installs for it (a
CMake config and, when built with CMake 4.3 or newer, a CPS file), then
pkg-config, then a plain search for its library and header. A copy found by the
plain search alone carries no version to check.

The [gr-deps](https://github.com/gnuradio/gnuradio4-deps) superbuild
builds all of them except Python into one prefix
(`-DTARGET_GR_CORE=ON -DTARGET_GR_BLOCKS=ON`).

Point `CMAKE_PREFIX_PATH` at the prefixes containing the installed core SDK and
the dependencies:

```bash
git clone https://github.com/gnuradio/gnuradio4-blocks.git
cd gnuradio4-blocks

cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  "-DCMAKE_PREFIX_PATH=/path/to/gnuradio4-prefix;/path/to/gr-deps-prefix"
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

Install into the prefix used by the rest of the GNU Radio 4 environment:

```bash
cmake --install build --prefix /path/to/gnuradio4-prefix
```

Useful configuration options are:

- `ENABLE_EXAMPLES` (default: `ON`): build examples and benchmarks; the
  benchmarks use core's harness, so core must be built with its tests
- `ENABLE_TESTING` (default: `ON`): build and register tests
- `GR4_ENABLE_AUDIO` (default: `OFF`): build audio blocks; native builds use
  libsoundio, while Emscripten builds use the Web Audio backend
- `GR4_ENABLE_SDR` (default: `OFF`): build the SDR block family; its SoapySDR
  source/sink blocks build when SoapySDR 0.8 or newer is found
- `GR4_ENABLE_HTTP_TESTS` (default: `OFF`): enable HTTP integration tests
- `GR4_ENABLE_PYTHON` (default: `OFF`): build the Python block and its test;
  needs Python 3.12 or later with its development files and NumPy
- `GR4_PKG_VERSION` (default: `4.0.0-git`): version recorded in the installed
  `gnuradio4Blocks.pc` metadata

## Using the Blocks

An installation exports the camel-case `gnuradio4Blocks` CMake package and
targets in the `gnuradio4::` namespace. Link the interface target for the block
family whose headers you use; for example:

```cmake
find_package(gnuradio4Blocks CONFIG REQUIRED)

add_executable(my_flowgraph main.cpp)
target_link_libraries(my_flowgraph PRIVATE gnuradio4::gr-basic)
```

Other installed family targets include `gnuradio4::gr-common`,
`gnuradio4::gr-testing`, `gnuradio4::gr-electrical`, `gnuradio4::gr-fileio`,
`gnuradio4::gr-filter`, `gnuradio4::gr-fourier`, `gnuradio4::gr-http`, and
`gnuradio4::gr-math`. Public headers are installed below
`include/gnuradio-4.0`.

An installation also carries the `gnuradio4Library` package for code that
uses only the algorithm library:

```cmake
find_package(gnuradio4Library CONFIG REQUIRED)
target_link_libraries(my_target PRIVATE gnuradio4::gnuradio-algorithm)
```

## Formatting and Restyled

Pull requests run [Restyled](https://restyled.io/) against every file changed by
the PR. The repository's `.restyled.yaml` limits that check to the same formatter
set used by `gnuradio4-core`:

- clang-format 18 for C and C++
- cmake-format for CMake files
- Prettier for Markdown and YAML
- shellcheck for shell scripts
- Black for Python
- a general whitespace check

The CI job uses `fail-on-differences`, so it fails whenever one of those tools
would modify a changed file. The formatted result must be committed to the PR
branch before the check will pass.

The preferred local workflow uses the formatter versions pinned in
`.pre-commit-config.yaml`. Follow the official
[pre-commit installation instructions](https://pre-commit.com/), then install
the Git hook from the repository root:

```bash
pre-commit install
```

The installed hook formats and validates staged files when committing. To check
and format the entire tree explicitly before submitting a PR, run:

```bash
pre-commit run --all-files
```

Some hooks modify files on their first pass. Review those changes, stage them,
and run the command again; a clean second run matches the expected Restyled
result. To process only currently staged files, use:

```bash
pre-commit run
```

Alternatively, run the actual Restyled pipeline locally with the
[Restyler CLI](https://github.com/restyled-io/restyler) and Docker. From the
repository root, run:

```bash
restyle \
  --no-commit \
  --no-clean \
  --fail-on-differences \
  .
```

This reads `.restyled.yaml`, runs the configured formatter containers, and
formats files in place. It exits nonzero when it makes changes. Review and commit
those changes, then run the command again; a clean second run should pass. The
`--no-clean` option prevents Restyle from removing untracked files, while
`--no-commit` leaves all formatter changes for review. Running against `.` checks
the entire repository; the GitHub check limits its input to files changed by the
pull request.

The formatter policies are defined by `.clang-format`, `.cmake-format.yaml`, and
`.pre-commit-config.yaml`. Avoid substituting another formatter or version,
because it may produce a different layout and fail the CI comparison.

### Block namespaces and registry names

Public block types and their plugin registry names use the namespace of their
owning block module:

| Module target | C++ namespace and registry prefix |
| ------------- | --------------------------------- |
| `audio`       | `gr::blocks::audio::`             |
| `basic`       | `gr::blocks::basic::`             |
| `electrical`  | `gr::blocks::electrical::`        |
| `fileio`      | `gr::blocks::fileio::`            |
| `filter`      | `gr::blocks::filter::`            |
| `fourier`     | `gr::blocks::fourier::`           |
| `http`        | `gr::blocks::http::`              |
| `math`        | `gr::blocks::math::`              |
| `sdr`         | `gr::blocks::sdr::`               |
| `testing`     | `gr::blocks::testing::`           |

For example, use `gr::blocks::math::Multiply<float>` in C++ and
`gr::blocks::math::Multiply<float32>` as its registry key. New blocks must
follow the same `gr::blocks::<module>::<block>` convention for both their
concrete C++ type and any quoted alias supplied to `GR_REGISTER_BLOCK`.

Each block lives in `gr::blocks::<module>` and registers under that name. C++
code, serialized flowgraphs and registry clients use these names. The algorithm
layer keeps its own namespaces (`gr::filter`, `gr::math` and the like).

## SDK Images

Pushes to `main` publish profile-specific SDK images to the GitHub Container
Registry. They contain compatible core, algorithm-library, and default blocks
installations under `/opt/gnuradio4`:

```text
ghcr.io/gnuradio/gnuradio4-blocks-sdk:<sha-or-main>-<platform>-<compiler>-<profile>
```

Published profiles cover the Ubuntu 24.04 GCC 14 and Clang 20, Ubuntu 26.04
GCC, and Fedora 44 Clang workflow variants. Use a complete tag such as
`main-ubuntu-24.04-gcc14-release`; no generic `main` tag is published. The SDK
image is configured with examples, tests, audio, and SDR disabled.

The Ubuntu 26.04 images are built for `x86-64-v3` (AVX2, FMA, BMI2) and run only
on a processor that has them. They set `CFLAGS` and `CXXFLAGS` to
`-march=x86-64-v3`, and a project configured in them compiles for the same
target. A project that passes its own `CMAKE_CXX_FLAGS` replaces that default
and names the target itself. The other x86-64 images keep the baseline.

## License

Unless otherwise noted, this project is licensed under the [MIT License](LICENSE).

Copyright (C) The GNU Radio Authors<br>
Copyright (C) Contributors to the GNU Radio Project<br>
Copyright (C) FAIR - Facility for Antiproton & Ion Research, Darmstadt, Germany

## Helpful Links

- [GNU Radio website](https://gnuradio.org/)
- [GNU Radio wiki](https://wiki.gnuradio.org/)
- [Issue tracker](https://github.com/gnuradio/gnuradio4-blocks/issues)
- [GNU Radio Matrix chat](https://chat.gnuradio.org/)
- [GNU Radio mailing list](https://lists.gnu.org/mailman/listinfo/discuss-gnuradio)
