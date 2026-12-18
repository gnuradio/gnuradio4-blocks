#include <boost/ut.hpp>

#include <gnuradio-4.0/algorithm/fileio/FileIoHelpers.hpp>

#include <string>
#include <string_view>

const boost::ut::suite<"FileIO Helpers tests"> fileIoHelpersTests = [] {
    using namespace boost::ut;
    using namespace gr;
    namespace fio = gr::algorithm::fileio::detail;
    using namespace std::string_literals;

    "startsWithScheme"_test = [] {
        expect(fio::startsWithScheme("http://x") == true);
        expect(fio::startsWithScheme("https://x") == true);
        expect(fio::startsWithScheme("file:/x") == true);
        expect(fio::startsWithScheme("abc") == false);
        expect(fio::startsWithScheme("1abc:") == false);
        expect(fio::startsWithScheme("ab+c:") == false);
        expect(fio::startsWithScheme(":x") == false);
    };

    "schemeOf"_test = [] {
        expect(eq(fio::schemeOf("http://x"), "http"s));
        expect(eq(fio::schemeOf("file:/x"), "file"s));
        expect(eq(fio::schemeOf("abc"), ""s));
        expect(eq(fio::schemeOf("ab+c:"), ""s));
        expect(eq(fio::schemeOf(":x"), ""s));
    };

    "isHttpUri / isFileUri"_test = [] {
        expect(fio::isHttpUri("http://x") == true);
        expect(fio::isHttpUri("https://x") == true);
        expect(fio::isHttpUri("ftp://x") == false);
        expect(fio::isHttpUri("HTTP://x") == true);
        expect(fio::isFileUri("file:/x") == true);
        expect(fio::isFileUri("FILE:/x") == true);
    };

    "classifyUri"_test = [] {
        expect(fio::classifyUri("/tmp/x") == fio::UriKind::LocalPath);
        expect(fio::classifyUri("tmp/x") == fio::UriKind::LocalPath);
        expect(fio::classifyUri("file:/tmp/x") == fio::UriKind::FileUri);
        expect(fio::classifyUri("http://x") == fio::UriKind::HttpUri);
        expect(fio::classifyUri("download:/x") == fio::UriKind::UnsupportedUri);
        expect(fio::classifyUri("dialog:/open") == fio::UriKind::UnsupportedUri);
        expect(fio::classifyUri("wrong_sch://wrong_uri") == fio::UriKind::UnsupportedUri);
        expect(fio::classifyUri("ftp://x") == fio::UriKind::UnsupportedUri);
    };

    "toLocalPath"_test = [] {
        expect(eq(fio::toLocalPath("/tmp/x").value(), "/tmp/x"s));
        expect(eq(fio::toLocalPath("tmp/x").value(), "tmp/x"s));
        expect(eq(fio::toLocalPath("file:/tmp/x").value(), "/tmp/x"s));
        expect(eq(fio::toLocalPath("file:/").value(), "/"s));
        expect(eq(fio::toLocalPath("file:///").value(), "/"s));
        expect(eq(fio::toLocalPath("file://localhost").value(), "/"s));
        expect(eq(fio::toLocalPath("file:////").value(), "/"s));
        expect(eq(fio::toLocalPath("file:/usr/local/bin").value(), "/usr/local/bin"s));
        expect(eq(fio::toLocalPath("file:///usr/local/bin").value(), "/usr/local/bin"s));
        expect(eq(fio::toLocalPath("file://localhost/usr/local/bin").value(), "/usr/local/bin"s));
        expect(eq(fio::toLocalPath("file:/usr///local/bin").value(), "/usr///local/bin"s));
        expect(eq(fio::toLocalPath("file:////////usr/local/bin").value(), "/usr/local/bin"s));
        expect(!fio::toLocalPath("http://x").has_value());
        auto r1 = fio::toLocalPath("file://host/etc");
        expect(!r1.has_value());

        auto r2 = fio::toLocalPath("file://example.com");
        expect(!r2.has_value());
    };

    "localFileName takes a plain path or a file: address"_test = [] {
        using gr::algorithm::fileio::localFileName;
        expect(eq(localFileName("file_name", "tmp/x").value_or(""), "tmp/x"s));
        expect(eq(localFileName("file_name", "/tmp/x").value_or(""), "/tmp/x"s));
        expect(eq(localFileName("file_name", "file:/tmp/x").value_or(""), "/tmp/x"s));
        expect(eq(localFileName("file_name", "file:///tmp/x").value_or(""), "/tmp/x"s));
        expect(eq(localFileName("file_name", "FILE://localhost/tmp/x").value_or(""), "/tmp/x"s));
        expect(eq(localFileName("file_name", "C:/x").value_or(""), "C:/x"s));
#ifdef _WIN32
        expect(eq(localFileName("file_name", "file:///C:/x").value_or(""), "C:/x"s));
#else
        // the address names the absolute path /C:/x, which holds `:/`
        expect(eq(fio::toLocalPath("file:///C:/x").value_or(""), "/C:/x"s));
        expect(!localFileName("file_name", "file:///C:/x").has_value());
#endif

        for (const std::string_view address : {"http://host/x", "HTTPS://host/x", "ftp://host/x", "ftp:/host/x", "download:/x", "dialog:/open", "tmp/a:/b", "file:x", "FILE:x", "file:///d/a:/x", "C:/a:/x"}) {
            expect(!localFileName("file_name", address).has_value()) << address;
        }
        expect(!localFileName("file_name", "file://host/etc").has_value());
    };

    "httpAddress takes an http: or https: address"_test = [] {
        using gr::algorithm::fileio::httpAddress;
        expect(eq(httpAddress("url", "http://host/x").value_or(""), "http://host/x"s));
        expect(eq(httpAddress("url", "HTTPS://host/x").value_or(""), "HTTPS://host/x"s));

        for (const std::string_view address : {"", "tmp/x", "/tmp/x", "file:/tmp/x", "file:///tmp/x", "ftp://host/x", "download:/x"}) {
            expect(!httpAddress("url", address).has_value()) << address;
        }
    };
};

int main() {}
