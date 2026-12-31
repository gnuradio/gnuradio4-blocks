// SPDX-License-Identifier: MIT
// Standalone native regression. Supply a fresh disposable directory.
#include <gnuradio-4.0/algorithm/fileio/FileIo.hpp>
#include <array>
#include <cassert>
#include <filesystem>
#include <fstream>

int main(int argc, char** argv) {
    namespace io = gr::algorithm::fileio;
    namespace fs = std::filesystem;
    if (argc != 2 || !fs::create_directory(argv[1])) return 2;
    const auto dest = fs::path(argv[1]) / "record.bin";
    const auto blocked = (dest / "unwritable").string();
    const std::array<std::uint8_t, 4> bytes{11, 0, 255, 27};
    const auto sync = io::write(dest.string(), bytes);
    assert(sync && fs::file_size(dest) == bytes.size());
    const auto refused = io::write(blocked, bytes);
    assert(!refused);
    for (int i = 0; i < 512; ++i) {
        const bool invalid = i % 4 == 0;
        auto pending = io::writeAsync(invalid ? blocked : dest.string(), bytes);
        assert(pending);
        pending->wait();
        assert(pending->finished());
        assert(pending->result().has_value() == !invalid);
        assert(fs::file_size(dest) == bytes.size());
        std::array<std::uint8_t, 4> actual{};
        std::ifstream file(dest, std::ios::binary);
        file.read(reinterpret_cast<char*>(actual.data()), actual.size());
        assert(actual == bytes);
    }
    std::puts("PASS local completion, 384 async writes and 128 asynchronous storage errors");
}
