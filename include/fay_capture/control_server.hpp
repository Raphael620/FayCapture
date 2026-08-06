#pragma once

#include <functional>
#include <string>

namespace fay_capture {

class ControlServer {
public:
    using Handler = std::function<std::string(const std::string&)>;

    explicit ControlServer(std::string socket_path);
    ~ControlServer();

    ControlServer(const ControlServer&) = delete;
    ControlServer& operator=(const ControlServer&) = delete;

    bool open(std::string& error);
    void close() noexcept;
    void poll(const Handler& handler) noexcept;

private:
    std::string socket_path_;
    int listener_fd_ = -1;
};

}  // namespace fay_capture
