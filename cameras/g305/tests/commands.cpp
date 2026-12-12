// Command-line contract for the g305 capture tool, run as a child process.
#include "test_support.hpp"
#include <fcntl.h>
#include <fstream>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;

namespace {
namespace fs = std::filesystem;
using namespace armgs::test;

struct Result {
    int status;
    std::string out;
    std::string err;
};

Result run(const fs::path &binary, const std::vector<std::string> &args, const fs::path &scratch) {
    const auto out_path = scratch / "stdout";
    const auto err_path = scratch / "stderr";
    posix_spawn_file_actions_t actions;
    REQUIRE(posix_spawn_file_actions_init(&actions) == 0);
    REQUIRE(posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, "/dev/null", O_RDONLY, 0) == 0);
    REQUIRE(posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, out_path.c_str(),
                                             O_WRONLY | O_CREAT | O_TRUNC, 0644) == 0);
    REQUIRE(posix_spawn_file_actions_addopen(&actions, STDERR_FILENO, err_path.c_str(),
                                             O_WRONLY | O_CREAT | O_TRUNC, 0644) == 0);
    std::vector<std::string> storage{binary.string()};
    storage.insert(storage.end(), args.begin(), args.end());
    std::vector<char *> argv;
    for (auto &item : storage)
        argv.push_back(item.data());
    argv.push_back(nullptr);

    pid_t pid = -1;
    REQUIRE(posix_spawn(&pid, binary.c_str(), &actions, nullptr, argv.data(), environ) == 0);
    posix_spawn_file_actions_destroy(&actions);
    int raw = 0;
    REQUIRE(waitpid(pid, &raw, 0) == pid);

    std::ifstream out(out_path), err(err_path);
    REQUIRE(bool(out) && bool(err));
    return {WIFEXITED(raw) ? WEXITSTATUS(raw) : -1,
            {std::istreambuf_iterator<char>(out), {}},
            {std::istreambuf_iterator<char>(err), {}}};
}
} // namespace

int main() {
    const char *binary = std::getenv("G305_BIN");
    REQUIRE(binary);
    TempDir scratch("g305-commands");

    // Help is a successful no-op that documents the accepted options.
    const auto help = run(binary, {"--help"}, scratch.path());
    REQUIRE(help.status == 0);
    REQUIRE(help.out.find("--capture") != std::string::npos);

    // A non-positive frame count is rejected before the device is opened.
    const auto invalid =
        run(binary, {"--capture", (scratch / "unused").string(), "--count", "0"}, scratch.path());
    REQUIRE(invalid.status == 1);
    REQUIRE(invalid.err.find("Expected positive integer") != std::string::npos);
}
