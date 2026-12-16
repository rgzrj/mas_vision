#include "rm_utils/io/media_recorder.hpp"
#include "tests/common/test.hpp"

#include <exception>
#include <fstream>
#include <string>

#ifdef __linux__
#include <csignal>
#include <sys/resource.h>

namespace
{
void check_flush_failure(const std::filesystem::path &root)
{
    tool::MediaRecorder recorder(root, 0, {});
    rlimit previous{};
    tests::require(getrlimit(RLIMIT_FSIZE, &previous) == 0, "Cannot read file size limit");
    const auto previous_handler = std::signal(SIGXFSZ, SIG_IGN);
    tests::require(previous_handler != SIG_ERR, "Cannot suppress file size signal");
    auto limited     = previous;
    limited.rlim_cur = 0;
    if (setrlimit(RLIMIT_FSIZE, &limited) != 0)
    {
        std::signal(SIGXFSZ, previous_handler);
        throw std::runtime_error("Cannot set file size limit");
    }

    // 时间表头仍在缓冲区，将文件大小限制为零以触发最终刷新的写入错误。
    std::exception_ptr failure;
    try
    {
        recorder.close();
    }
    catch (...)
    {
        failure = std::current_exception();
    }
    const bool limit_restored  = setrlimit(RLIMIT_FSIZE, &previous) == 0;
    const bool signal_restored = std::signal(SIGXFSZ, previous_handler) != SIG_ERR;
    tests::require(limit_restored && signal_restored, "Cannot restore file size limit or signal handler");
    tests::require(bool(failure), "Timestamp flush failure was ignored");
    try
    {
        std::rethrow_exception(failure);
    }
    catch (const std::runtime_error &error)
    {
        tests::require(std::string(error.what()).find(tool::utf8(recorder.directory() / "timestamps.csv")) !=
                           std::string::npos,
                       "Flush error omitted the timestamp file path");
    }
}
} // namespace
#endif

int main()
{
    return tests::run("media_recorder_test",
                      []
                      {
                          using tests::require;
                          tests::TemporaryDirectory temporary;
                          tool::MediaRecorder recorder(temporary.path / "normal", 0, {});
                          recorder.close();
                          recorder.close();
                          std::ifstream timestamps(recorder.directory() / "timestamps.csv");
                          std::string header;
                          std::getline(timestamps, header);
                          require(header == "frame,media_seconds", "Timestamp header was not flushed");
                          timestamps.close();

                          tool::MediaRecorder no_sidecar(temporary.path / "disabled", 0, {.save_timestamps = false});
                          no_sidecar.close();
                          require(!std::filesystem::exists(no_sidecar.directory() / "timestamps.csv"),
                                  "Disabled timestamps still created a sidecar");

                          bool rejected = false;
                          try
                          {
                              tool::MediaReader invalid(temporary.path / "missing", "invalid");
                          }
                          catch (const std::runtime_error &error)
                          {
                              rejected = std::string(error.what()).find("input.media_type") != std::string::npos;
                          }
                          require(rejected, "Invalid media type error omitted input.media_type");
#ifdef __linux__
                          check_flush_failure(temporary.path / "flush_failure");
#endif
                      });
}
