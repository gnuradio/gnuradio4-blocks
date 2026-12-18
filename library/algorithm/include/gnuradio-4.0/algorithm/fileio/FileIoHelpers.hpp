#ifndef FILEIOHELPERS_HPP
#define FILEIOHELPERS_HPP

#include <expected>
#include <gnuradio-4.0/Message.hpp>

namespace gr::algorithm::fileio {

struct Capabilities {
    bool httpEnabled = false; // GR_HTTP_ENABLED or fetch()
};

inline Capabilities capabilities() noexcept {
    Capabilities c{};

#if __EMSCRIPTEN__
    c.httpEnabled = true; // We always compile with emscripten fetch here
#else

#if GR_HTTP_ENABLED
    c.httpEnabled = true;
#else
    c.httpEnabled = false;
#endif
#endif
    return c;
}

namespace detail {
[[nodiscard]] inline bool ciEquals(std::string_view a, std::string_view b) {
    if (a.size() != b.size()) {
        return false;
    }
    return std::ranges::equal(a, b, [](char ac, char bc) { return std::tolower(static_cast<unsigned char>(ac)) == std::tolower(static_cast<unsigned char>(bc)); });
}

[[nodiscard]] inline bool startsWithScheme(std::string_view uri) {
    const auto p = uri.find(":/");
    if (p == std::string_view::npos || p == 0UZ) {
        return false;
    }
    for (char c : uri.substr(0, p)) {
        if (!std::isalpha(static_cast<unsigned char>(c))) {
            return false;
        }
    }
    return true;
}

[[nodiscard]] inline std::string_view schemeOf(std::string_view uri) {
    if (!startsWithScheme(uri)) {
        return {};
    }
    return uri.substr(0, uri.find(":/"));
}

[[nodiscard]] inline bool isHttpUri(std::string_view uri) {
    const auto sc = schemeOf(uri);
    return ciEquals(sc, "http") || ciEquals(sc, "https");
}

[[nodiscard]] inline bool isFileUri(std::string_view uri) { return ciEquals(schemeOf(uri), "file"); }

/// A single letter before `:/`, as in `C:/x`, is a drive, not a scheme.
[[nodiscard]] inline bool startsWithDrive(std::string_view uri) { return uri.size() >= 3UZ && std::isalpha(static_cast<unsigned char>(uri[0])) && uri.substr(1UZ, 2UZ) == ":/"; }

enum class UriKind {
    LocalPath,
    FileUri,
    HttpUri,
    UnsupportedUri,
};

[[nodiscard]] inline UriKind classifyUri(std::string_view uri) {
    if (startsWithDrive(uri)) {
        uri.remove_prefix(2UZ);
    } else if (startsWithScheme(uri)) {
        if (isFileUri(uri)) {
            return UriKind::FileUri;
        }
        if (isHttpUri(uri)) {
            return UriKind::HttpUri;
        }
        return UriKind::UnsupportedUri;
    }
    if (uri.contains(":/")) {
        return UriKind::UnsupportedUri;
    }
    return UriKind::LocalPath;
}

[[nodiscard]] inline std::expected<std::string, gr::Error> toLocalPath(std::string_view uri) {
    const auto uriKind = classifyUri(uri);
    if (uriKind == UriKind::LocalPath) {
        return std::string(uri);
    }
    if (uriKind == UriKind::FileUri) {
        const auto       colon = uri.find(':');
        std::string_view rest  = (colon == std::string_view::npos) ? std::string_view{} : uri.substr(colon + 1);
        std::string_view path;
        if (rest.starts_with("//")) {
            rest.remove_prefix(2);
            const auto             slash     = rest.find('/');
            const std::string_view authority = (slash == std::string_view::npos) ? rest : rest.substr(0, slash);
            path                             = (slash == std::string_view::npos) ? std::string_view{} : rest.substr(slash);
            if (!authority.empty() && authority != "localhost") {
                return std::unexpected(gr::Error{std::format("URI (`{}`) with non-local host (`{}`) is not supported.", uri, authority)});
            }
        } else {
            path = rest;
        }

        const auto first = path.find_first_not_of('/');
        path             = (first == std::string_view::npos) ? std::string_view{} : path.substr(first);
#ifdef _WIN32
        if (startsWithDrive(path)) {
            return std::string(path);
        }
#endif
        return std::format("/{}", path);
    }
    return std::unexpected(gr::Error{std::format("not a local file input: {}", uri)});
}

} // namespace detail

/// @brief The local path that a block's file name setting names: a plain path unchanged, a `file:` address as its path.
///
/// The function accepts only names that the reader and the writer take as the local file it returns. A drive path such
/// as `C:/x` is a plain path. On Windows `file:///C:/x` gives `C:/x`. On other platforms it gives `/C:/x`, and the
/// function refuses that path for its `:/`. It refuses every other address, `http:` and `https:` among them, and any
/// other path that contains `:/`, which reads as an address. It also refuses a `file:` name with no slash after the
/// colon, such as `file:x`, which the reader and the writer would take as a relative path. The error names the
/// setting and the reason.
[[nodiscard]] inline std::expected<std::string, gr::Error> localFileName(std::string_view setting, std::string_view value) {
    const auto refused = [&] { return std::unexpected(gr::Error{std::format("{} '{}' must be a plain path or a file: address", setting, value)}); };

    const auto uriKind          = detail::classifyUri(value);
    const auto colon            = value.find(':');
    const bool fileWithoutSlash = uriKind == detail::UriKind::LocalPath && colon != std::string_view::npos && detail::ciEquals(value.substr(0, colon), "file");
    if ((uriKind != detail::UriKind::LocalPath && uriKind != detail::UriKind::FileUri) || fileWithoutSlash) {
        return refused();
    }
    auto path = detail::toLocalPath(value);
    if (!path.has_value()) {
        return std::unexpected(gr::Error{std::format("{} '{}' must name a local file: {}", setting, value, path.error().message)});
    }
    if (detail::classifyUri(path.value()) != detail::UriKind::LocalPath) {
        return refused();
    }
    return path;
}

/// @brief The address that a block's HTTP setting names, which must be an `http:` or `https:` address.
///
/// A plain path, a `file:` address and every other address are refused, with an error that names the setting.
[[nodiscard]] inline std::expected<std::string, gr::Error> httpAddress(std::string_view setting, std::string_view value) {
    if (detail::classifyUri(value) != detail::UriKind::HttpUri) {
        return std::unexpected(gr::Error{std::format("{} '{}' must be an http: or https: address", setting, value)});
    }
    return std::string(value);
}

} // namespace gr::algorithm::fileio
#endif // FILEIOHELPERS_HPP
