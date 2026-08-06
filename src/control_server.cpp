#include "fay_capture/control_server.hpp"

#include <cerrno>
#include <cstring>
#include <filesystem>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <utility>

namespace fay_capture {

ControlServer::ControlServer(std::string socket_path) : socket_path_(std::move(socket_path)) {}

ControlServer::~ControlServer() {
    close();
}

bool ControlServer::open(std::string& error) {
    if (socket_path_.empty()) return true;
    sockaddr_un address{};
    if (socket_path_.size() >= sizeof(address.sun_path)) {
        error = "control socket path is too long";
        return false;
    }
    std::error_code ec;
    const auto parent = std::filesystem::path(socket_path_).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent, ec);
    if (ec) {
        error = "cannot create control socket directory: " + ec.message();
        return false;
    }

    listener_fd_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (listener_fd_ < 0) {
        error = "cannot create control socket: " + std::string(std::strerror(errno));
        return false;
    }
    (void)::unlink(socket_path_.c_str());
    address.sun_family = AF_UNIX;
    std::strncpy(address.sun_path, socket_path_.c_str(), sizeof(address.sun_path) - 1U);
    if (::bind(listener_fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0 ||
        ::listen(listener_fd_, 8) != 0) {
        error = "cannot bind control socket: " + std::string(std::strerror(errno));
        close();
        return false;
    }
    const int flags = ::fcntl(listener_fd_, F_GETFL, 0);
    if (flags < 0 || ::fcntl(listener_fd_, F_SETFL, flags | O_NONBLOCK) != 0) {
        error = "cannot make control socket non-blocking: " +
                std::string(std::strerror(errno));
        close();
        return false;
    }
    return true;
}

void ControlServer::close() noexcept {
    if (listener_fd_ >= 0) {
        (void)::close(listener_fd_);
        listener_fd_ = -1;
    }
    if (!socket_path_.empty()) (void)::unlink(socket_path_.c_str());
}

void ControlServer::poll(const Handler& handler) noexcept {
    if (listener_fd_ < 0 || !handler) return;
    while (true) {
        const int client_fd = ::accept4(listener_fd_, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
        if (client_fd < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return;
            return;
        }
        pollfd client_poll{};
        client_poll.fd = client_fd;
        client_poll.events = POLLIN;
        const int ready = ::poll(&client_poll, 1, 10);
        char buffer[4096]{};
        const ssize_t bytes = ready > 0
            ? ::recv(client_fd, buffer, sizeof(buffer) - 1U, MSG_DONTWAIT)
            : 0;
        if (bytes > 0) {
            buffer[bytes] = '\0';
            const std::string response = handler(std::string(buffer));
            (void)::send(client_fd, response.data(), response.size(), MSG_NOSIGNAL);
        }
        (void)::close(client_fd);
    }
}

}  // namespace fay_capture
