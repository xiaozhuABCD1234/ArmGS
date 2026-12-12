#pragma once
#include "camera.hpp"
#include <memory>
#include <string>

namespace armgs {
class G305 final : public Camera {
public:
    G305();
    ~G305() override;
    static std::vector<std::string> serials();
    void start(CameraConfig config = {}) override;
    Frame capture() override;
    void stop() override;

private:
    struct Session;
    std::unique_ptr<Session> session_;
};
}
