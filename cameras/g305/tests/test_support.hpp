#pragma once
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <string_view>

namespace armgs::test {

#define REQUIRE(condition)                                                    \
    ::armgs::test::require(static_cast<bool>(condition), #condition, __FILE__, \
                           __LINE__)

inline void require(bool ok, std::string_view condition, const char *file, int line) {
    if (!ok)
        throw std::runtime_error(std::string(file) + ":" + std::to_string(line) +
                                 ": requirement failed: " + std::string(condition));
}

// Scratch directory removed recursively at scope exit.
class TempDir {
  public:
    explicit TempDir(std::string_view prefix) {
        const char *base = std::getenv("TEST_TMPDIR");
        auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        dir = std::filesystem::path(base ? base : std::filesystem::temp_directory_path()) /
              (std::string(prefix) + "-" + std::to_string(stamp));
        if (!std::filesystem::create_directories(dir))
            throw std::runtime_error("cannot create " + dir.string());
    }
    ~TempDir() {
        std::error_code ignored;
        std::filesystem::remove_all(dir, ignored);
    }
    TempDir(const TempDir &) = delete;
    TempDir &operator=(const TempDir &) = delete;

    const std::filesystem::path &path() const { return dir; }
    std::filesystem::path operator/(std::string_view name) const { return dir / name; }

  private:
    std::filesystem::path dir;
};

} // namespace armgs::test
