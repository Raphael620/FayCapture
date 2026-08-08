#include <gpiod.h>

#include <atomic>
#include <chrono>
#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <poll.h>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace {

std::atomic<bool> stop_requested{false};

void signal_handler(int) {
    stop_requested.store(true, std::memory_order_relaxed);
}

struct Options {
    std::string control_socket = "/tmp/fay_capture_control.sock";
    std::string algorithm_socket = "/tmp/fay_algorithm_control.sock";
    bool button_enabled = false;
    std::string button_line = "PIN_07,PIN_7";
    std::string button_chip = "gpiochip4";
    int button_offset = 8;
    bool button_active_low = true;
    int button_debounce_ms = 60;
    std::string module_led_line = "PIN_11";
    std::string module_led_chip = "gpiochip4";
    int module_led_offset = 9;
    bool module_led_active_low = false;
    bool module_led_enabled = false;
    std::string board_led_line = "GPIO1_A6_LED1,GPIO1_A6,LED1";
    std::string board_led_chip = "gpiochip1";
    int board_led_offset = 6;
    bool board_led_active_low = true;
    std::string board_led_sysfs = "/sys/class/leds/user_led,/sys/class/leds/led1";
    bool board_led_enabled = true;
    int status_poll_ms = 250;
};

void usage(const char* executable) {
    std::cout << "Usage: " << executable << " [options]\n"
              << "  --control-socket PATH       Capture control socket\n"
              << "  --algorithm-socket PATH     Algorithm supervisor socket\n"
              << "  --button-enabled BOOL       Enable physical button\n"
              << "  --button-line NAME[,NAME]   Button GPIO line name\n"
              << "  --button-chip NAME          Chip for --button-offset\n"
              << "  --button-offset N           Line offset\n"
              << "  --button-active-low BOOL    Button polarity (default: 1)\n"
              << "  --button-debounce-ms N      Debounce interval\n"
              << "  --module-led-line NAME      External module LED line\n"
              << "  --module-led-chip NAME      Chip for --module-led-offset\n"
              << "  --module-led-offset N       External LED line offset\n"
              << "  --module-led-active-low BOOL External LED polarity\n"
              << "  --module-led-enabled BOOL   Enable external LED\n"
              << "  --board-led-line NAME       Board LED line name[,fallbacks]\n"
              << "  --board-led-chip NAME       Chip for --board-led-offset\n"
              << "  --board-led-offset N        Board LED line offset\n"
              << "  --board-led-active-low BOOL Board LED polarity (default: 1)\n"
              << "  --board-led-sysfs PATHS     LED class directory[,fallbacks]\n"
              << "  --board-led-enabled BOOL    Enable board LED\n"
              << "  --status-poll-ms N          Capture status interval\n";
}

bool parse_bool(const std::string& value) {
    if (value == "1" || value == "true" || value == "on" || value == "yes") return true;
    if (value == "0" || value == "false" || value == "off" || value == "no") return false;
    throw std::runtime_error("invalid boolean value: " + value);
}

int parse_int(const std::string& value, const char* name) {
    try {
        std::size_t consumed = 0;
        const int parsed = std::stoi(value, &consumed);
        if (consumed != value.size()) throw std::invalid_argument("trailing characters");
        return parsed;
    } catch (const std::exception&) {
        throw std::runtime_error(std::string("invalid ") + name + ": " + value);
    }
}

Options parse_options(int argc, char** argv) {
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        const auto next = [&]() -> std::string {
            if (index + 1 >= argc) throw std::runtime_error("missing value for " + argument);
            return argv[++index];
        };
        if (argument == "--control-socket") options.control_socket = next();
        else if (argument == "--algorithm-socket") options.algorithm_socket = next();
        else if (argument == "--button-enabled") options.button_enabled = parse_bool(next());
        else if (argument == "--button-line") options.button_line = next();
        else if (argument == "--button-chip") options.button_chip = next();
        else if (argument == "--button-offset") options.button_offset = parse_int(next(), "button offset");
        else if (argument == "--button-active-low") options.button_active_low = parse_bool(next());
        else if (argument == "--button-debounce-ms") options.button_debounce_ms = parse_int(next(), "debounce interval");
        else if (argument == "--module-led-line") options.module_led_line = next();
        else if (argument == "--module-led-chip") options.module_led_chip = next();
        else if (argument == "--module-led-offset") options.module_led_offset = parse_int(next(), "module LED offset");
        else if (argument == "--module-led-active-low") options.module_led_active_low = parse_bool(next());
        else if (argument == "--module-led-enabled") options.module_led_enabled = parse_bool(next());
        else if (argument == "--board-led-line") options.board_led_line = next();
        else if (argument == "--board-led-chip") options.board_led_chip = next();
        else if (argument == "--board-led-offset") options.board_led_offset = parse_int(next(), "board LED offset");
        else if (argument == "--board-led-active-low") options.board_led_active_low = parse_bool(next());
        else if (argument == "--board-led-sysfs") options.board_led_sysfs = next();
        else if (argument == "--board-led-enabled") options.board_led_enabled = parse_bool(next());
        else if (argument == "--status-poll-ms") options.status_poll_ms = parse_int(next(), "status interval");
        else if (argument == "-h" || argument == "--help") {
            usage(argv[0]);
            std::exit(EXIT_SUCCESS);
        } else {
            throw std::runtime_error("unknown argument: " + argument);
        }
    }
    if (options.button_debounce_ms < 1 || options.status_poll_ms < 25 ||
        (options.button_offset < -1) || (options.module_led_offset < -1) ||
        (options.board_led_offset < -1)) {
        throw std::runtime_error("invalid hardware controller option value");
    }
    return options;
}

std::vector<std::string> split_names(const std::string& names) {
    std::vector<std::string> result;
    std::size_t start = 0;
    while (start <= names.size()) {
        const std::size_t end = names.find(',', start);
        std::string item = names.substr(start, end == std::string::npos ? end : end - start);
        const auto first = item.find_first_not_of(" \t");
        const auto last = item.find_last_not_of(" \t");
        if (first != std::string::npos) result.emplace_back(item.substr(first, last - first + 1U));
        if (end == std::string::npos) break;
        start = end + 1U;
    }
    return result;
}

class GpioLine {
public:
    GpioLine() = default;
    ~GpioLine() { close(); }

    GpioLine(const GpioLine&) = delete;
    GpioLine& operator=(const GpioLine&) = delete;

    bool open_input(const std::string& names, const std::string& chip_name,
                    int offset, std::string& error) {
        if (!open_line(names, chip_name, offset, error)) return false;
        if (gpiod_line_request_input(line_, "fay_hardware_controller") != 0) {
            error = "cannot request GPIO input: " + std::string(std::strerror(errno));
            close();
            return false;
        }
        input_requested_ = true;
        return true;
    }

    bool open_output(const std::string& names, const std::string& chip_name, int offset,
                     bool active_low, std::string& error) {
        if (!open_line(names, chip_name, offset, error)) return false;
        active_low_ = active_low;
        if (gpiod_line_request_output(line_, "fay_hardware_controller", physical(false)) != 0) {
            error = "cannot request GPIO output: " + std::string(std::strerror(errno));
            close();
            return false;
        }
        output_requested_ = true;
        return true;
    }

    [[nodiscard]] bool valid() const noexcept { return line_ != nullptr; }

    int read(bool active_low) const noexcept {
        if (!line_ || !input_requested_) return -1;
        const int value = gpiod_line_get_value(line_);
        return value < 0 ? -1 : (active_low ? value == 0 : value == 1) ? 1 : 0;
    }

    void set(bool enabled) noexcept {
        if (line_ && output_requested_) (void)gpiod_line_set_value(line_, physical(enabled));
    }

private:
    int physical(bool enabled) const noexcept {
        return enabled == active_low_ ? 0 : 1;
    }

    bool open_line(const std::string& names, const std::string& chip_name, int offset,
                   std::string& error) {
        for (const std::string& name : split_names(names)) {
            line_ = gpiod_line_find(name.c_str());
            if (line_ != nullptr) {
                chip_ = gpiod_line_get_chip(line_);
                owns_chip_ = true;
                return true;
            }
        }
        if (offset >= 0 && !chip_name.empty()) {
            chip_ = gpiod_chip_open_by_name(chip_name.c_str());
            if (!chip_) {
                error = "cannot open GPIO chip " + chip_name + ": " + std::string(std::strerror(errno));
                return false;
            }
            line_ = gpiod_chip_get_line(chip_, static_cast<unsigned int>(offset));
            if (!line_) {
                error = "cannot get GPIO line " + std::to_string(offset) + " from " + chip_name;
                close();
                return false;
            }
            owns_chip_ = true;
            return true;
        }
        error = "GPIO line not found: " + names;
        return false;
    }

    void close() noexcept {
        if (line_ != nullptr) {
            if (input_requested_ || output_requested_) gpiod_line_release(line_);
            line_ = nullptr;
        }
        if (owns_chip_ && chip_ != nullptr) {
            gpiod_chip_close(chip_);
            chip_ = nullptr;
        }
        input_requested_ = false;
        output_requested_ = false;
    }

    gpiod_line* line_ = nullptr;
    gpiod_chip* chip_ = nullptr;
    bool owns_chip_ = false;
    bool input_requested_ = false;
    bool output_requested_ = false;
    bool active_low_ = false;
};

class SysfsLed {
public:
    bool open(const std::filesystem::path& directory) {
        brightness_ = directory / "brightness";
        trigger_ = directory / "trigger";
        if (::access(brightness_.c_str(), W_OK) != 0) {
            brightness_.clear();
            return false;
        }
        std::ofstream trigger(trigger_);
        if (trigger.good()) trigger << "none\n";
        return true;
    }

    [[nodiscard]] bool valid() const noexcept { return !brightness_.empty(); }

    void set(bool enabled) const noexcept {
        if (brightness_.empty()) return;
        std::ofstream output(brightness_);
        if (output.good()) output << (enabled ? "1\n" : "0\n");
    }

private:
    std::filesystem::path brightness_;
    std::filesystem::path trigger_;
};

int connect_socket(const std::string& path) {
    if (path.empty() || path.size() >= sizeof(sockaddr_un{}.sun_path)) return -1;
    const int socket_fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (socket_fd < 0) return -1;
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::strncpy(address.sun_path, path.c_str(), sizeof(address.sun_path) - 1U);
    if (::connect(socket_fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
        (void)::close(socket_fd);
        return -1;
    }
    return socket_fd;
}

std::string control_request(const std::string& path, const std::string& command) {
    const int socket_fd = connect_socket(path);
    if (socket_fd < 0) return {};
    const std::string request = command + "\n";
    if (::send(socket_fd, request.data(), request.size(), MSG_NOSIGNAL) < 0) {
        (void)::close(socket_fd);
        return {};
    }
    (void)::shutdown(socket_fd, SHUT_WR);
    std::string response;
    char buffer[4096]{};
    while (response.size() < 64U * 1024U) {
        pollfd descriptor{socket_fd, POLLIN, 0};
        if (::poll(&descriptor, 1, 300) <= 0) break;
        const ssize_t bytes = ::recv(socket_fd, buffer, sizeof(buffer), 0);
        if (bytes <= 0) break;
        response.append(buffer, static_cast<std::size_t>(bytes));
    }
    (void)::close(socket_fd);
    return response;
}

bool json_bool(const std::string& json, const char* field, bool fallback) {
    const std::string key = std::string("\"") + field + "\":";
    const std::size_t position = json.find(key);
    if (position == std::string::npos) return fallback;
    const std::size_t value = position + key.size();
    if (json.compare(value, 4, "true") == 0) return true;
    if (json.compare(value, 5, "false") == 0) return false;
    return fallback;
}

std::string json_string(const std::string& json, const char* field) {
    const std::string key = std::string("\"") + field + "\":\"";
    const std::size_t start = json.find(key);
    if (start == std::string::npos) return {};
    const std::size_t value_start = start + key.size();
    const std::size_t value_end = json.find('"', value_start);
    return value_end == std::string::npos ? std::string{} : json.substr(value_start, value_end - value_start);
}

void toggle_recording(const Options& options) {
    const std::string status = control_request(options.control_socket, "status");
    if (status.empty()) {
        std::cerr << "Button ignored: capture control socket is unavailable\n";
        return;
    }
    if (json_bool(status, "recording", false)) {
        const std::string session = json_string(status, "session");
        const std::string stopped = control_request(options.control_socket, "stop_recording");
        if (!json_bool(stopped, "ok", false)) {
            std::cerr << "Button stop_recording failed: " << stopped;
            return;
        }
        if (!session.empty() && !options.algorithm_socket.empty()) {
            const std::string snapshot = control_request(options.algorithm_socket, "snapshot " + session);
            if (!json_bool(snapshot, "ok", false)) {
                std::cerr << "Algorithm snapshot failed: " << snapshot;
            }
        }
        std::cout << "Button: recording stopped\n";
    } else {
        const std::string started = control_request(options.control_socket, "start_recording");
        if (!json_bool(started, "ok", false)) {
            std::cerr << "Button start_recording failed: " << started;
            return;
        }
        std::cout << "Button: recording started\n";
    }
}

class StatusLed {
public:
    void add_gpio(GpioLine* line) { gpio_lines_.push_back(line); }
    void set(bool enabled) const noexcept {
        if (have_state_ && enabled == last_state_) return;
        if (sysfs_.valid()) sysfs_.set(enabled);
        for (GpioLine* line : gpio_lines_) line->set(enabled);
        last_state_ = enabled;
        have_state_ = true;
    }
    SysfsLed& sysfs() noexcept { return sysfs_; }

private:
    SysfsLed sysfs_;
    std::vector<GpioLine*> gpio_lines_;
    mutable bool have_state_ = false;
    mutable bool last_state_ = false;
};

int main_impl(const Options& options) {
    GpioLine button;
    if (options.button_enabled && (!options.button_line.empty() || options.button_offset >= 0)) {
        std::string error;
        if (!button.open_input(options.button_line, options.button_chip, options.button_offset, error)) {
            std::cerr << "Button disabled: " << error << '\n';
        } else {
            std::cout << "Button GPIO ready: " << options.button_line << '\n';
        }
    }

    GpioLine module_led;
    StatusLed status_led;
    if (options.board_led_enabled) {
        bool sysfs_ready = false;
        for (const std::string& path : split_names(options.board_led_sysfs)) {
            if (status_led.sysfs().open(path)) {
                std::cout << "Board LED ready via " << path << '\n';
                sysfs_ready = true;
                break;
            }
        }
        if (!sysfs_ready) {
            std::string error;
            if (module_led.open_output(options.board_led_line, options.board_led_chip,
                                       options.board_led_offset, options.board_led_active_low, error)) {
                status_led.add_gpio(&module_led);
                std::cout << "Board LED ready via " << options.board_led_line << '\n';
            } else {
                std::cerr << "Board LED unavailable: " << error << '\n';
            }
        }
    }

    GpioLine external_led;
    if (options.module_led_enabled) {
        std::string error;
        if (external_led.open_output(options.module_led_line, options.module_led_chip,
                                     options.module_led_offset, options.module_led_active_low, error)) {
            status_led.add_gpio(&external_led);
            std::cout << "External module LED ready\n";
        } else {
            std::cerr << "External module LED unavailable: " << error << '\n';
        }
    }

    bool previous_raw = false;
    bool stable_pressed = false;
    bool have_button_state = false;
    auto raw_changed = std::chrono::steady_clock::now();
    auto next_status = std::chrono::steady_clock::now();
    bool have_status = false;
    bool running = false;
    bool healthy = false;
    bool recording = false;

    while (!stop_requested.load(std::memory_order_relaxed)) {
        const auto now = std::chrono::steady_clock::now();
        if (button.valid()) {
            const int value = button.read(options.button_active_low);
            if (value >= 0) {
                const bool pressed = value != 0;
                if (!have_button_state) {
                    // Establish the initial level without treating a held button as a click.
                    previous_raw = pressed;
                    stable_pressed = pressed;
                    have_button_state = true;
                    raw_changed = now;
                } else if (pressed != previous_raw) {
                    previous_raw = pressed;
                    raw_changed = now;
                } else if (pressed != stable_pressed &&
                           std::chrono::duration_cast<std::chrono::milliseconds>(now - raw_changed).count() >=
                               options.button_debounce_ms) {
                    stable_pressed = pressed;
                    if (stable_pressed) toggle_recording(options);
                }
            }
        }

        if (now >= next_status) {
            const std::string status = control_request(options.control_socket, "status");
            have_status = !status.empty();
            if (have_status) {
                running = json_bool(status, "running", false);
                healthy = json_bool(status, "healthy", false);
                recording = json_bool(status, "recording", false);
            }
            next_status = now + std::chrono::milliseconds(options.status_poll_ms);
        }

        const bool fault = !have_status || !running || !healthy;
        const bool blink = fault || recording;
        const auto blink_period = fault ? 180 : 650;
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();
        const bool led_on = !blink || ((elapsed_ms / blink_period) % 2 == 0);
        status_led.set(led_on);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    status_led.set(false);
    return EXIT_SUCCESS;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        std::signal(SIGINT, signal_handler);
        std::signal(SIGTERM, signal_handler);
        return main_impl(parse_options(argc, argv));
    } catch (const std::exception& exception) {
        std::cerr << "Error: " << exception.what() << '\n';
        usage(argv[0]);
        return EXIT_FAILURE;
    }
}
