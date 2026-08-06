#include <fcntl.h>
#include <sched.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "fay_capture/control_server.hpp"

namespace {

std::atomic<bool> g_stop{false};

void signal_handler(int) {
    g_stop.store(true, std::memory_order_relaxed);
}

struct Options {
    std::string socket_path = "/tmp/fay_algorithm_control.sock";
    std::filesystem::path status_path = "/tmp/fay-runtime/spatial-status.json";
    bool enabled = true;
    bool vio_enabled = true;
    bool hand_enabled = true;
    std::string vio_cpus = "6,7";
    std::string hand_cpus = "0-3";
    std::filesystem::path vio_executable;
    std::filesystem::path hand_executable;
    std::string vio_shm = "/fay_capture_vio";
    std::string preview_shm = "/fay_capture_preview";
    std::filesystem::path vio_calibration;
    std::filesystem::path vio_config;
    std::filesystem::path trajectory_path;
    std::filesystem::path vio_status_path;
    std::filesystem::path detector_path;
    std::filesystem::path landmark_path;
    std::filesystem::path anchors_path;
    std::filesystem::path hand_calibration;
    std::filesystem::path hands_path;
    std::filesystem::path hand_status_path;
    std::filesystem::path vio_log;
    std::filesystem::path hand_log;
    int hand_fps = 20;
    int detector_interval = 5;
};

bool parse_bool(const std::string& value) {
    std::string normalized;
    normalized.reserve(value.size());
    std::transform(value.begin(), value.end(), std::back_inserter(normalized),
                   [](unsigned char character) {
                       return static_cast<char>(std::tolower(character));
                   });
    if (normalized == "1" || normalized == "true" || normalized == "on" ||
        normalized == "yes" || normalized == "enabled") {
        return true;
    }
    if (normalized == "0" || normalized == "false" || normalized == "off" ||
        normalized == "no" || normalized == "disabled") {
        return false;
    }
    throw std::runtime_error("invalid boolean value: " + value);
}

void usage(const char* executable) {
    std::cout << "Usage: " << executable << " [options]\n"
              << "  --socket PATH             Algorithm control socket\n"
              << "  --status PATH             Spatial runtime status JSON\n"
              << "  --enabled BOOL            Initial aggregate spatial switch\n"
              << "  --vio-enabled BOOL        Allow Basalt process\n"
              << "  --hand-enabled BOOL       Allow RKNN Hand process\n"
              << "  --vio-cpus LIST           Basalt CPU list, for example 6,7\n"
              << "  --hand-cpus LIST          Hand CPU list, for example 0-3\n"
              << "  --vio-executable PATH     fay_vio_basalt executable\n"
              << "  --hand-executable PATH    fay_hand_tracker executable\n"
              << "  --vio-shm NAME            VIO shared memory name\n"
              << "  --preview-shm NAME        Preview shared memory name\n"
              << "  --vio-calib PATH          Basalt calibration JSON\n"
              << "  --vio-config PATH         Basalt runtime JSON\n"
              << "  --trajectory PATH         VIO trajectory CSV\n"
              << "  --vio-status PATH         VIO timing status JSON\n"
              << "  --detector PATH           RKNN detector model\n"
              << "  --landmark PATH           RKNN landmark model\n"
              << "  --anchors PATH            ONNX palm anchors (.npy)\n"
              << "  --hand-calib PATH         Factory stereo calibration\n"
              << "  --hands PATH              Hand JSONL output\n"
              << "  --hand-status PATH        Hand live status JSON\n"
              << "  --vio-log PATH            Basalt log\n"
              << "  --hand-log PATH           Hand log\n"
              << "  --hand-fps FPS            Hand processing cap\n"
              << "  --detector-interval N     Tracking frames between detectors\n";
}

Options parse_options(int argc, char** argv) {
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        const auto next = [&]() -> std::string {
            if (index + 1 >= argc) throw std::runtime_error("missing value for " + argument);
            return argv[++index];
        };
        if (argument == "--socket") options.socket_path = next();
        else if (argument == "--status") options.status_path = next();
        else if (argument == "--enabled") options.enabled = parse_bool(next());
        else if (argument == "--vio-enabled") options.vio_enabled = parse_bool(next());
        else if (argument == "--hand-enabled") options.hand_enabled = parse_bool(next());
        else if (argument == "--vio-cpus") options.vio_cpus = next();
        else if (argument == "--hand-cpus") options.hand_cpus = next();
        else if (argument == "--vio-executable") options.vio_executable = next();
        else if (argument == "--hand-executable") options.hand_executable = next();
        else if (argument == "--vio-shm") options.vio_shm = next();
        else if (argument == "--preview-shm") options.preview_shm = next();
        else if (argument == "--vio-calib") options.vio_calibration = next();
        else if (argument == "--vio-config") options.vio_config = next();
        else if (argument == "--trajectory") options.trajectory_path = next();
        else if (argument == "--vio-status") options.vio_status_path = next();
        else if (argument == "--detector") options.detector_path = next();
        else if (argument == "--landmark") options.landmark_path = next();
        else if (argument == "--anchors") options.anchors_path = next();
        else if (argument == "--hand-calib") options.hand_calibration = next();
        else if (argument == "--hands") options.hands_path = next();
        else if (argument == "--hand-status") options.hand_status_path = next();
        else if (argument == "--vio-log") options.vio_log = next();
        else if (argument == "--hand-log") options.hand_log = next();
        else if (argument == "--hand-fps") options.hand_fps = std::stoi(next());
        else if (argument == "--detector-interval") {
            options.detector_interval = std::stoi(next());
        } else if (argument == "-h" || argument == "--help") {
            usage(argv[0]);
            std::exit(EXIT_SUCCESS);
        } else {
            throw std::runtime_error("unknown argument: " + argument);
        }
    }
    if (options.socket_path.empty() || options.status_path.empty() || options.hand_fps < 1 ||
        options.detector_interval < 1) {
        throw std::runtime_error("invalid supervisor option");
    }
    if (options.vio_enabled && (options.vio_executable.empty() ||
                                options.vio_calibration.empty() || options.vio_config.empty() ||
                                options.trajectory_path.empty() || options.vio_status_path.empty())) {
        throw std::runtime_error("incomplete VIO supervisor options");
    }
    if (options.hand_enabled && (options.hand_executable.empty() ||
                                 options.detector_path.empty() || options.landmark_path.empty() ||
                                 options.hand_calibration.empty() || options.hands_path.empty() ||
                                 options.hand_status_path.empty())) {
        throw std::runtime_error("incomplete Hand supervisor options");
    }
    return options;
}

std::vector<int> parse_cpu_list(const std::string& specification) {
    std::vector<int> cpus;
    std::istringstream input(specification);
    std::string token;
    while (std::getline(input, token, ',')) {
        if (token.empty()) throw std::runtime_error("empty CPU token");
        const std::size_t dash = token.find('-');
        const int first = std::stoi(token.substr(0, dash));
        const int last = dash == std::string::npos ? first : std::stoi(token.substr(dash + 1U));
        if (first < 0 || last < first || last >= CPU_SETSIZE) {
            throw std::runtime_error("invalid CPU range: " + token);
        }
        for (int cpu = first; cpu <= last; ++cpu) cpus.push_back(cpu);
    }
    if (cpus.empty()) throw std::runtime_error("empty CPU list");
    return cpus;
}

int process_exit_code(int status) {
    if (WIFEXITED(status)) return WEXITSTATUS(status);
    if (WIFSIGNALED(status)) return 128 + WTERMSIG(status);
    return status;
}

class ChildProcess {
public:
    explicit ChildProcess(std::string name) : name_(std::move(name)) {}

    bool start(const std::vector<std::string>& arguments, const std::string& cpu_spec,
               const std::filesystem::path& log_path, std::string& error) {
        if (running()) return true;
        std::vector<int> cpus;
        try {
            cpus = parse_cpu_list(cpu_spec);
        } catch (const std::exception& exception) {
            error = name_ + " CPU affinity: " + exception.what();
            return false;
        }
        std::error_code filesystem_error;
        if (!log_path.parent_path().empty()) {
            std::filesystem::create_directories(log_path.parent_path(), filesystem_error);
        }
        if (filesystem_error) {
            error = "cannot create " + name_ + " log directory: " + filesystem_error.message();
            return false;
        }

        const pid_t child = ::fork();
        if (child < 0) {
            error = "cannot fork " + name_;
            return false;
        }
        if (child == 0) {
            (void)::setpgid(0, 0);
            cpu_set_t set;
            CPU_ZERO(&set);
            for (const int cpu : cpus) CPU_SET(cpu, &set);
            if (::sched_setaffinity(0, sizeof(set), &set) != 0) _exit(126);
            const int log_fd = ::open(log_path.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
            if (log_fd < 0) _exit(126);
            (void)::dup2(log_fd, STDOUT_FILENO);
            (void)::dup2(log_fd, STDERR_FILENO);
            if (log_fd > STDERR_FILENO) (void)::close(log_fd);
            std::vector<char*> argv;
            argv.reserve(arguments.size() + 1U);
            for (const std::string& item : arguments) {
                argv.push_back(const_cast<char*>(item.c_str()));
            }
            argv.push_back(nullptr);
            ::execv(argv.front(), argv.data());
            _exit(127);
        }
        pid_ = child;
        ++starts_;
        last_exit_code_.reset();
        return true;
    }

    bool poll() {
        if (pid_ <= 0) return false;
        int status = 0;
        const pid_t result = ::waitpid(pid_, &status, WNOHANG);
        if (result == 0) return false;
        if (result == pid_) {
            last_exit_code_ = process_exit_code(status);
            pid_ = -1;
            return true;
        }
        if (result < 0 && errno == ECHILD) {
            pid_ = -1;
            return true;
        }
        return false;
    }

    void stop(std::chrono::milliseconds timeout) {
        if (pid_ <= 0) return;
        (void)::kill(pid_, SIGTERM);
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (poll()) return;
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
        }
        (void)::kill(pid_, SIGKILL);
        int status = 0;
        if (::waitpid(pid_, &status, 0) == pid_) last_exit_code_ = process_exit_code(status);
        pid_ = -1;
    }

    [[nodiscard]] bool running() const { return pid_ > 0; }
    [[nodiscard]] pid_t pid() const { return pid_; }
    [[nodiscard]] std::uint64_t starts() const { return starts_; }
    [[nodiscard]] const std::optional<int>& last_exit_code() const { return last_exit_code_; }

private:
    std::string name_;
    pid_t pid_ = -1;
    std::uint64_t starts_ = 0;
    std::optional<int> last_exit_code_;
};

std::string json_escape(const std::string& value) {
    std::ostringstream output;
    for (const char character : value) {
        if (character == '\\' || character == '"') output << '\\' << character;
        else if (character == '\n') output << "\\n";
        else if (character == '\r') output << "\\r";
        else output << character;
    }
    return output.str();
}

void write_atomic(const std::filesystem::path& path, const std::string& payload) {
    if (path.empty()) return;
    std::error_code error;
    if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path(), error);
    if (error) return;
    const std::filesystem::path temporary = path.string() + ".tmp";
    std::ofstream output(temporary, std::ios::out | std::ios::trunc);
    if (!output.is_open()) return;
    output << payload << '\n';
    output.close();
    std::filesystem::rename(temporary, path, error);
    if (error) {
        std::filesystem::remove(path, error);
        error.clear();
        std::filesystem::rename(temporary, path, error);
    }
    if (error) std::filesystem::remove(temporary, error);
}

std::string trim_command(std::string command) {
    while (!command.empty() && std::isspace(static_cast<unsigned char>(command.back()))) {
        command.pop_back();
    }
    const auto first = std::find_if_not(command.begin(), command.end(), [](unsigned char value) {
        return std::isspace(value) != 0;
    });
    command.erase(command.begin(), first);
    return command;
}

class AlgorithmSupervisor {
public:
    explicit AlgorithmSupervisor(Options options)
        : options_(std::move(options)), desired_enabled_(options_.enabled),
          vio_("vio"), hand_("hand") {}

    void initialize() {
        if (desired_enabled_) start_all();
        else write_status();
    }

    std::string handle(const std::string& raw_command) {
        const std::string command = trim_command(raw_command);
        if (command == "start") {
            if (!desired_enabled_) {
                desired_enabled_ = true;
                start_all();
            }
        } else if (command == "stop") {
            desired_enabled_ = false;
            stop_all();
        } else if (command == "restart") {
            desired_enabled_ = false;
            stop_all();
            desired_enabled_ = true;
            start_all();
        } else if (command == "status") {
            poll_children();
        } else if (command == "shutdown") {
            g_stop.store(true, std::memory_order_relaxed);
        } else if (command.rfind("snapshot ", 0) == 0) {
            const std::filesystem::path session = command.substr(9);
            if (session.empty() || !snapshot(session)) {
                return "{\"ok\":false,\"error\":\"cannot snapshot spatial results\"}\n";
            }
        } else {
            return "{\"ok\":false,\"error\":\"unknown algorithm command\"}\n";
        }
        write_status();
        return status_json() + '\n';
    }

    void poll_children() {
        bool changed = false;
        if (vio_.poll()) {
            changed = true;
            if (desired_enabled_ && options_.vio_enabled) last_error_ = "VIO process exited";
        }
        if (hand_.poll()) {
            changed = true;
            if (desired_enabled_ && options_.hand_enabled) last_error_ = "Hand process exited";
        }
        if (changed) write_status();
    }

    void shutdown() {
        desired_enabled_ = false;
        stop_all();
        write_status();
    }

    void write_status() const { write_atomic(options_.status_path, status_json()); }

private:
    void append_vio_segment_marker() {
        if (options_.trajectory_path.empty()) return;
        std::error_code error;
        if (!options_.trajectory_path.parent_path().empty()) {
            std::filesystem::create_directories(options_.trajectory_path.parent_path(), error);
        }
        if (error) return;
        std::ofstream output(options_.trajectory_path, std::ios::out | std::ios::app);
        if (output.is_open()) output << "# spatial-generation " << generation_ << '\n';
    }

    void clear_live_status() {
        std::error_code error;
        std::filesystem::remove(options_.vio_status_path, error);
        error.clear();
        std::filesystem::remove(options_.hand_status_path, error);
    }

    bool snapshot(const std::filesystem::path& session) const {
        std::error_code error;
        std::filesystem::create_directories(session, error);
        if (error) return false;
        const std::array<std::pair<std::filesystem::path, std::filesystem::path>, 5> files{{
            {options_.trajectory_path, session / "vio.csv"},
            {options_.hands_path, session / "hands.jsonl"},
            {options_.vio_status_path, session / "vio_status.json"},
            {options_.hand_status_path, session / "hand_status.json"},
            {options_.status_path, session / "spatial_status.json"}}};
        bool copied = false;
        for (const auto& [source, destination] : files) {
            if (source.empty() || !std::filesystem::is_regular_file(source)) continue;
            error.clear();
            std::filesystem::copy_file(source, destination,
                                       std::filesystem::copy_options::overwrite_existing, error);
            if (!error) copied = true;
        }
        return copied;
    }

    void start_all() {
        ++generation_;
        last_error_.clear();
        clear_live_status();
        if (options_.vio_enabled) {
            append_vio_segment_marker();
            const std::vector<std::string> arguments{
                options_.vio_executable.string(), "--shm", options_.vio_shm,
                "--calib", options_.vio_calibration.string(), "--config",
                options_.vio_config.string(), "--trajectory", options_.trajectory_path.string(),
                "--status", options_.vio_status_path.string(), "--append"};
            std::string error;
            if (!vio_.start(arguments, options_.vio_cpus, options_.vio_log, error)) {
                last_error_ = error;
            }
        }
        if (options_.hand_enabled) {
            const std::vector<std::string> arguments{
                options_.hand_executable.string(), "--shm", options_.preview_shm,
                "--detector", options_.detector_path.string(), "--landmark",
                options_.landmark_path.string(), "--anchors", options_.anchors_path.string(),
                "--calib", options_.hand_calibration.string(),
                "--output", options_.hands_path.string(), "--status",
                options_.hand_status_path.string(), "--max-fps", std::to_string(options_.hand_fps),
                "--detector-interval", std::to_string(options_.detector_interval)};
            std::string error;
            if (!hand_.start(arguments, options_.hand_cpus, options_.hand_log, error)) {
                if (!last_error_.empty()) last_error_ += "; ";
                last_error_ += error;
            }
        }
        write_status();
    }

    void stop_all() {
        hand_.stop(std::chrono::seconds(2));
        vio_.stop(std::chrono::seconds(2));
        write_status();
    }

    [[nodiscard]] bool configured() const {
        return options_.vio_enabled || options_.hand_enabled;
    }

    [[nodiscard]] bool healthy() const {
        if (!desired_enabled_) return true;
        return (!options_.vio_enabled || vio_.running()) &&
               (!options_.hand_enabled || hand_.running());
    }

    [[nodiscard]] std::string state_name() const {
        if (!configured()) return "disabled_by_config";
        if (!desired_enabled_) return "disabled";
        return healthy() ? "running" : "degraded";
    }

    static void append_child_json(std::ostringstream& output, bool configured,
                                  const ChildProcess& child) {
        output << "{\"configured\":" << (configured ? "true" : "false")
               << ",\"running\":" << (child.running() ? "true" : "false")
               << ",\"pid\":" << (child.running() ? std::to_string(child.pid()) : "null")
               << ",\"starts\":" << child.starts() << ",\"last_exit_code\":";
        if (child.last_exit_code()) output << *child.last_exit_code();
        else output << "null";
        output << '}';
    }

    [[nodiscard]] std::string status_json() const {
        std::ostringstream output;
        output << "{\"ok\":true,\"available\":true,\"enabled\":"
               << (desired_enabled_ ? "true" : "false")
               << ",\"configured\":" << (configured() ? "true" : "false")
               << ",\"healthy\":" << (healthy() ? "true" : "false")
               << ",\"state\":\"" << state_name() << "\",\"generation\":"
               << generation_ << ",\"vio\":";
        append_child_json(output, options_.vio_enabled, vio_);
        output << ",\"hand\":";
        append_child_json(output, options_.hand_enabled, hand_);
        output << ",\"error\":\"" << json_escape(last_error_) << "\"}";
        return output.str();
    }

    Options options_;
    bool desired_enabled_ = true;
    std::uint64_t generation_ = 0;
    std::string last_error_;
    ChildProcess vio_;
    ChildProcess hand_;
};

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options options = parse_options(argc, argv);
        ::signal(SIGINT, signal_handler);
        ::signal(SIGTERM, signal_handler);

        fay_capture::ControlServer control(options.socket_path);
        std::string error;
        if (!control.open(error)) throw std::runtime_error(error);

        AlgorithmSupervisor supervisor(options);
        supervisor.initialize();
        std::cout << "Algorithm supervisor ready at " << options.socket_path << '\n';
        auto next_status = std::chrono::steady_clock::now();
        while (!g_stop.load(std::memory_order_relaxed)) {
            control.poll([&supervisor](const std::string& command) {
                return supervisor.handle(command);
            });
            supervisor.poll_children();
            const auto now = std::chrono::steady_clock::now();
            if (now >= next_status) {
                supervisor.write_status();
                next_status = now + std::chrono::milliseconds(500);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
        control.close();
        supervisor.shutdown();
        return EXIT_SUCCESS;
    } catch (const std::exception& exception) {
        std::cerr << "Error: " << exception.what() << '\n';
        usage(argv[0]);
        return EXIT_FAILURE;
    }
}
