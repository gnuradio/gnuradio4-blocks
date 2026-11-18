#include <boost/ut.hpp>

#include <string>

#include <gnuradio-4.0/http/HttpBlock.hpp>
#include <gnuradio-4.0/testing/InitChecks.hpp>

// The settings of the http blocks: these cases need no server, so they run where the HTTP cases of qa_HttpBlock do not.
const boost::ut::suite<"http block settings"> httpSettingsTests = [] {
    using namespace boost::ut;

    "an http block refuses an empty url or one that is not an http: or https: address"_test = [] {
        expect(gr::testing::initRefused<gr::blocks::http::HttpSource>({})) << "a source with no url";
        expect(gr::testing::initRefused<gr::blocks::http::HttpSink>({})) << "a sink with no url";
        expect(gr::testing::initRefused<gr::blocks::http::HttpSource>({{"url", std::string("file:/x")}})) << "a source with a file: url";
        expect(gr::testing::initRefused<gr::blocks::http::HttpSink>({{"url", std::string("file:/x")}})) << "a sink with a file: url";
    };

#if !defined(__EMSCRIPTEN__) && !GR_HTTP_ENABLED
    // a build with no HTTP client accepts an http: url and refuses it only when the reader starts
    "HttpSource refuses at start a url the reader does not take"_test = [] {
        using gr::lifecycle::State;
        gr::blocks::http::HttpSource source({{"url", std::string("http://nowhere.invalid/")}});
        expect(fatal(source.check({}).has_value()));
        expect(fatal(source.changeStateTo(State::INITIALISED).has_value()));
        const auto started = source.changeStateTo(State::RUNNING);
        expect(!started.has_value());
    };
#endif
};

int main() { /* not needed for UT */ }
