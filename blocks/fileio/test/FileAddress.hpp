#ifndef GNURADIO_FILEIO_TEST_FILE_ADDRESS_HPP
#define GNURADIO_FILEIO_TEST_FILE_ADDRESS_HPP

#include <filesystem>
#include <format>
#include <string>

namespace gr::blocks::fileio::test {

// The file: address of an absolute path: file:///tmp/x for /tmp/x, and file:///C:/x for the drive path C:\x. The
// address takes the path with forward slashes, and a drive path needs the slash before it, since file://C:/x names
// the host C:.
[[nodiscard]] inline std::string fileAddress(const std::filesystem::path& path) {
    const std::string generic = path.generic_string();
    return generic.starts_with('/') ? std::format("file://{}", generic) : std::format("file:///{}", generic);
}

} // namespace gr::blocks::fileio::test

#endif // GNURADIO_FILEIO_TEST_FILE_ADDRESS_HPP
