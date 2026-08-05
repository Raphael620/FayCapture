#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "fay_capture/preview_shm.hpp"

namespace {

std::atomic<bool> g_stop{false};

void signal_handler(int) {
    g_stop.store(true, std::memory_order_relaxed);
}

struct Options {
    std::string shm_name = "/fay_capture_preview";
    int port = 8080;
    int fps = 10;
    int jpeg_quality = 80;
    int max_width = 1600;
    std::filesystem::path trajectory_path = "/tmp/fay_orbslam3_trajectory.csv";
    std::filesystem::path vio_status_path;
};

struct CacheStatus {
    bool has_frame = false;
    std::uint64_t stream_sequence = 0;
    std::uint64_t published_monotonic_ns = 0;
};

void usage(const char* executable) {
    std::cout << "Usage: " << executable << " [options]\n"
              << "  --shm NAME       POSIX shared-memory name (default: /fay_capture_preview)\n"
              << "  --port PORT      HTTP port (default: 8080)\n"
              << "  --fps FPS        MJPEG encoding cap (default: 10)\n"
              << "  --quality 1-100  JPEG quality (default: 80)\n"
              << "  --max-width PX   Max side-by-side preview width (default: 1600)\n"
              << "  --trajectory P   VIO live trajectory CSV (default: /tmp/fay_orbslam3_trajectory.csv)\n"
              << "  --vio-status P   VIO timing JSON (optional)\n";
}

Options parse_options(int argc, char** argv) {
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        const auto next = [&]() -> std::string {
            if (index + 1 >= argc) {
                throw std::runtime_error("missing value for " + argument);
            }
            return argv[++index];
        };
        if (argument == "--shm") {
            options.shm_name = next();
        } else if (argument == "--port") {
            options.port = std::stoi(next());
        } else if (argument == "--fps") {
            options.fps = std::stoi(next());
        } else if (argument == "--quality") {
            options.jpeg_quality = std::stoi(next());
        } else if (argument == "--max-width") {
            options.max_width = std::stoi(next());
        } else if (argument == "--trajectory") {
            options.trajectory_path = next();
        } else if (argument == "--vio-status") {
            options.vio_status_path = next();
        } else if (argument == "-h" || argument == "--help") {
            usage(argv[0]);
            std::exit(EXIT_SUCCESS);
        } else {
            throw std::runtime_error("unknown argument: " + argument);
        }
    }
    if (options.port < 1 || options.port > 65535 || options.fps < 1 ||
        options.jpeg_quality < 1 || options.jpeg_quality > 100 || options.max_width < 1) {
        throw std::runtime_error("invalid preview option value");
    }
    return options;
}

class JpegCache {
public:
    JpegCache(fay_capture::PreviewReader& reader, const Options& options)
        : reader_(reader), options_(options) {}

    ~JpegCache() {
        stop();
    }

    void start() {
        worker_ = std::thread(&JpegCache::run, this);
    }

    void stop() {
        running_.store(false, std::memory_order_release);
        cv_.notify_all();
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    bool wait_for_next(std::uint64_t& observed_generation, std::vector<std::uint8_t>& jpeg) {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait_for(lock, std::chrono::seconds(3), [this, &observed_generation] {
            return !running_.load(std::memory_order_acquire) ||
                   generation_ != observed_generation;
        });
        if (generation_ == observed_generation || jpeg_.empty()) {
            return false;
        }
        observed_generation = generation_;
        jpeg = jpeg_;
        return true;
    }

    [[nodiscard]] CacheStatus status() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return CacheStatus{!jpeg_.empty(), stream_sequence_, published_monotonic_ns_};
    }

private:
    void run() {
        fay_capture::PreviewFrame frame;
        std::uint64_t last_sequence = UINT64_MAX;
        const auto interval = std::chrono::milliseconds(1000 / options_.fps);
        while (running_.load(std::memory_order_acquire) && !g_stop.load()) {
            const auto deadline = std::chrono::steady_clock::now() + interval;
            if (reader_.read_latest(frame) && frame.metadata.stream_sequence != last_sequence &&
                frame.metadata.width > 0U && frame.metadata.height >= 2U &&
                frame.metadata.channels >= 1U) {
                const int type = frame.metadata.channels == 1U ? CV_8UC1 : CV_8UC3;
                cv::Mat stacked(static_cast<int>(frame.metadata.height),
                                static_cast<int>(frame.metadata.width), type, frame.pixels.data(),
                                static_cast<std::size_t>(frame.metadata.step));
                const int eye_height = stacked.rows / 2;
                cv::Mat top = stacked.rowRange(0, eye_height);
                cv::Mat bottom = stacked.rowRange(eye_height, eye_height * 2);
                cv::Mat side_by_side;
                cv::hconcat(top, bottom, side_by_side);
                if (side_by_side.cols > options_.max_width) {
                    const double scale = static_cast<double>(options_.max_width) /
                                         static_cast<double>(side_by_side.cols);
                    cv::resize(side_by_side, side_by_side, cv::Size(), scale, scale,
                               cv::INTER_AREA);
                }
                std::vector<std::uint8_t> encoded;
                const std::vector<int> parameters{cv::IMWRITE_JPEG_QUALITY,
                                                  options_.jpeg_quality};
                if (cv::imencode(".jpg", side_by_side, encoded, parameters)) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    jpeg_ = std::move(encoded);
                    ++generation_;
                    stream_sequence_ = frame.metadata.stream_sequence;
                    published_monotonic_ns_ = frame.published_monotonic_ns;
                    last_sequence = frame.metadata.stream_sequence;
                    cv_.notify_all();
                }
            }
            std::this_thread::sleep_until(deadline);
        }
    }

    fay_capture::PreviewReader& reader_;
    Options options_;
    std::atomic<bool> running_{true};
    std::thread worker_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::vector<std::uint8_t> jpeg_;
    std::uint64_t generation_ = 0;
    std::uint64_t stream_sequence_ = 0;
    std::uint64_t published_monotonic_ns_ = 0;
};

bool send_all(int socket_fd, const void* data, std::size_t bytes) {
    const auto* current = static_cast<const std::uint8_t*>(data);
    while (bytes > 0U) {
        const ssize_t sent = ::send(socket_fd, current, bytes, MSG_NOSIGNAL);
        if (sent <= 0) {
            return false;
        }
        current += static_cast<std::size_t>(sent);
        bytes -= static_cast<std::size_t>(sent);
    }
    return true;
}

bool send_text(int socket_fd, const std::string& text) {
    return send_all(socket_fd, text.data(), text.size());
}

std::string trajectory_json(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) return "{\"available\":false,\"points\":[]}";
    input.seekg(0, std::ios::end);
    const std::streamoff size = input.tellg();
    constexpr std::streamoff kTailBytes = 256 * 1024;
    const std::streamoff start = std::max<std::streamoff>(0, size - kTailBytes);
    input.seekg(start, std::ios::beg);
    std::string line;
    if (start != 0) std::getline(input, line);  // discard a partial first line
    std::deque<std::array<double, 4>> points;
    constexpr std::size_t kMaxPoints = 750;
    while (std::getline(input, line)) {
        std::istringstream row(line);
        std::string field;
        std::array<double, 4> point{};
        bool valid = true;
        for (std::size_t index = 0; index < 4; ++index) {
            if (!std::getline(row, field, ',') || field.empty()) {
                valid = false;
                break;
            }
            try {
                point[index] = std::stod(field);
            } catch (const std::exception&) {
                valid = false;
                break;
            }
        }
        if (!valid) continue;
        points.push_back(point);
        if (points.size() > kMaxPoints) points.pop_front();
    }
    std::ostringstream output;
    output.precision(10);
    output << "{\"available\":true,\"points\":[";
    bool first = true;
    for (const auto& point : points) {
        if (!first) output << ',';
        first = false;
        output << '[' << point[1] << ',' << point[2] << ',' << point[3] << ']';
    }
    output << "]}";
    return output.str();
}

std::string vio_status_json(const std::filesystem::path& path) {
    if (path.empty()) return "{\"available\":false}";
    std::error_code error;
    const auto bytes = std::filesystem::file_size(path, error);
    if (error || bytes == 0U || bytes > 4096U) return "{\"available\":false}";
    std::ifstream input(path, std::ios::binary);
    std::string payload(static_cast<std::size_t>(bytes), '\0');
    if (!input.read(payload.data(), static_cast<std::streamsize>(payload.size())) ||
        payload.front() != '{' || payload.back() != '}') return "{\"available\":false}";
    return payload;
}

void send_json(int socket_fd, const std::string& payload) {
    std::ostringstream response;
    response << "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-cache\r\n"
             << "Content-Length: " << payload.size() << "\r\nConnection: close\r\n\r\n" << payload;
    (void)send_text(socket_fd, response.str());
}

void serve_client(int socket_fd, std::shared_ptr<JpegCache> cache,
                  Options options, std::atomic<int>& active_clients) {
    const auto close_client = [&] {
        (void)::close(socket_fd);
        active_clients.fetch_sub(1, std::memory_order_relaxed);
    };
    timeval timeout{2, 0};
    (void)::setsockopt(socket_fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    char request[2048]{};
    const ssize_t received = ::recv(socket_fd, request, sizeof(request) - 1, 0);
    if (received <= 0) {
        close_client();
        return;
    }
    const std::string first_line(request, static_cast<std::size_t>(received));
    if (first_line.rfind("GET /stream.mjpg ", 0) == 0) {
        if (!send_text(socket_fd,
                       "HTTP/1.1 200 OK\r\n"
                       "Cache-Control: no-cache\r\n"
                       "Connection: close\r\n"
                       "Content-Type: multipart/x-mixed-replace; boundary=fayframe\r\n\r\n")) {
            close_client();
            return;
        }
        std::uint64_t generation = 0;
        std::vector<std::uint8_t> jpeg;
        while (!g_stop.load(std::memory_order_relaxed)) {
            // Keep the multipart response alive while the capture process is stopped or
            // between runs. Closing it after a quiet interval leaves browser pages frozen.
            if (!cache->wait_for_next(generation, jpeg)) {
                continue;
            }
            std::ostringstream header;
            header << "--fayframe\r\nContent-Type: image/jpeg\r\nContent-Length: "
                   << jpeg.size() << "\r\n\r\n";
            if (!send_text(socket_fd, header.str()) ||
                !send_all(socket_fd, jpeg.data(), jpeg.size()) ||
                !send_text(socket_fd, "\r\n")) {
                break;
            }
        }
        close_client();
        return;
    }
    if (first_line.rfind("GET /health ", 0) == 0) {
        constexpr std::uint64_t kStaleAfterNs = 1'500'000'000ULL;
        const CacheStatus status = cache->status();
        const std::uint64_t now = fay_capture::monotonic_now_ns();
        const bool live = status.has_frame && status.published_monotonic_ns <= now &&
                          now - status.published_monotonic_ns <= kStaleAfterNs;
        std::ostringstream body;
        body << "{\"live\":" << (live ? "true" : "false")
             << ",\"has_frame\":" << (status.has_frame ? "true" : "false")
             << ",\"stream_sequence\":" << status.stream_sequence
             << ",\"age_ms\":"
             << (status.has_frame && status.published_monotonic_ns <= now
                     ? (now - status.published_monotonic_ns) / 1'000'000ULL
                     : 0ULL)
             << "}";
        const std::string payload = body.str();
        send_json(socket_fd, payload);
        close_client();
        return;
    }
    if (first_line.rfind("GET /vio/trajectory ", 0) == 0) {
        send_json(socket_fd, trajectory_json(options.trajectory_path));
        close_client();
        return;
    }
    if (first_line.rfind("GET /vio/status ", 0) == 0) {
        send_json(socket_fd, vio_status_json(options.vio_status_path));
        close_client();
        return;
    }
    if (first_line.rfind("GET / ", 0) == 0) {
        static constexpr char kPage[] =
            "<!doctype html><html><head><meta charset=\"utf-8\"><title>FayCapture Live</title>"
            "<style>body{margin:0;background:#111;color:#ddd;font:14px sans-serif}"
            "main{max-width:1600px;margin:20px auto;padding:0 16px}img{width:100%;display:block}.grid{display:grid;grid-template-columns:2fr 1fr;gap:16px}"
            "canvas{width:100%;aspect-ratio:1;background:#181818;border:1px solid #444}#vio{margin:6px 0;font:13px ui-monospace,monospace;line-height:1.5}#status{margin:0 0 10px;color:#7ee787}#status.stale{color:#f2cc60}"
            "@media(max-width:900px){.grid{grid-template-columns:1fr}}</style></head>"
            "<body><main><div id=\"status\">Connecting preview…</div><div class=\"grid\"><img src=\"/stream.mjpg\" alt=\"Live stereo\">"
            "<section><div>VIO trajectory (top view X–Z, metres)</div><div id=\"vio\">Waiting for VIO pose…</div><canvas id=\"traj\" width=\"600\" height=\"600\"></canvas></section></div>"
            "<script>const s=document.getElementById('status');async function h(){try{const x=await fetch('/health',{cache:'no-store'});const j=await x.json();"
            "s.textContent=j.live?'Live · frame '+j.stream_sequence:'No current capture · last frame age '+j.age_ms+' ms';s.className=j.live?'':'stale'}catch(e){s.textContent='Preview status unavailable';s.className='stale'}}h();setInterval(h,1000)</script>"
            "<script>const c=document.getElementById('traj'),g=c.getContext('2d'),v=document.getElementById('vio'),f=n=>n.toFixed(3);async function t(){try{const R=await Promise.all([fetch('/vio/trajectory',{cache:'no-store'}),fetch('/vio/status',{cache:'no-store'})]),j=await R[0].json(),u=await R[1].json(),p=j.points||[];g.fillStyle='#181818';g.fillRect(0,0,c.width,c.height);if(!p.length){v.textContent='Waiting for VIO pose…';return}const q=p[p.length-1],D=Math.hypot(q[0],q[1],q[2]),T=u.available?' · '+u.algorithm+' processing: '+f(u.latest_ms)+' ms (avg '+f(u.average_ms)+' ms)':'';v.innerHTML='Current position (m): X '+f(q[0])+' · Y '+f(q[1])+' · Z '+f(q[2])+'<br>Distance from initial point: <b>'+f(D)+' m</b>'+T;let a=0,b=0,d=0,e=0;for(const w of p){a=Math.min(a,w[0]);b=Math.max(b,w[0]);d=Math.min(d,w[2]);e=Math.max(e,w[2])}const r=Math.max(b-a,e-d,.05)*1.25,x=(a+b)/2,z=(d+e)/2,P=w=>[c.width/2+(w[0]-x)*c.width/r,c.height/2-(w[2]-z)*c.height/r],O=P([0,0,0]);g.strokeStyle='#444';g.lineWidth=1;g.beginPath();g.moveTo(0,O[1]);g.lineTo(c.width,O[1]);g.moveTo(O[0],0);g.lineTo(O[0],c.height);g.stroke();g.strokeStyle='#58a6ff';g.lineWidth=2;g.beginPath();p.forEach((w,i)=>{const A=P(w);i?g.lineTo(A[0],A[1]):g.moveTo(A[0],A[1])});g.stroke();g.fillStyle='#3fb950';g.beginPath();g.arc(O[0],O[1],6,0,7);g.fill();g.fillStyle='#ddd';g.font='12px sans-serif';g.fillText('initial (0,0,0)',O[0]+8,O[1]-8);const A=P(q);g.fillStyle='#f85149';g.beginPath();g.arc(A[0],A[1],5,0,7);g.fill();g.fillStyle='#aaa';g.fillText('scale '+f(r)+' m',8,18)}catch(e){v.textContent='VIO status unavailable'}}t();setInterval(t,500)</script>"
            "</main></body></html>";
        std::ostringstream response;
        response << "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: "
                 << sizeof(kPage) - 1U << "\r\nConnection: close\r\n\r\n" << kPage;
        (void)send_text(socket_fd, response.str());
    } else {
        (void)send_text(socket_fd, "HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n");
    }
    close_client();
}

int open_listener(int port) {
    const int socket_fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (socket_fd < 0) {
        return -1;
    }
    int reuse = 1;
    (void)::setsockopt(socket_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = htons(static_cast<std::uint16_t>(port));
    if (::bind(socket_fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0 ||
        ::listen(socket_fd, 8) != 0) {
        (void)::close(socket_fd);
        return -1;
    }
    return socket_fd;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options options = parse_options(argc, argv);
        std::signal(SIGINT, signal_handler);
        std::signal(SIGTERM, signal_handler);

        fay_capture::PreviewReader reader(options.shm_name);
        std::string error;
        if (!reader.open(error)) {
            std::cerr << "Cannot open " << options.shm_name << ": " << error
                      << "\nStart fay_capture with --preview-shm " << options.shm_name << " first.\n";
            return EXIT_FAILURE;
        }
        auto cache = std::make_shared<JpegCache>(reader, options);
        cache->start();
        const int listener = open_listener(options.port);
        if (listener < 0) {
            std::cerr << "Cannot listen on port " << options.port << '\n';
            return EXIT_FAILURE;
        }
        std::cout << "Preview ready at http://0.0.0.0:" << options.port << "/\n";
        std::atomic<int> active_clients{0};
        while (!g_stop.load(std::memory_order_relaxed)) {
            fd_set read_set;
            FD_ZERO(&read_set);
            FD_SET(listener, &read_set);
            timeval timeout{1, 0};
            const int ready = ::select(listener + 1, &read_set, nullptr, nullptr, &timeout);
            if (ready <= 0) {
                continue;
            }
            const int client = ::accept(listener, nullptr, nullptr);
            if (client < 0) {
                continue;
            }
            if (active_clients.load(std::memory_order_relaxed) >= 4) {
                (void)send_text(client, "HTTP/1.1 503 Busy\r\nConnection: close\r\n\r\n");
                (void)::close(client);
                continue;
            }
            active_clients.fetch_add(1, std::memory_order_relaxed);
            std::thread(serve_client, client, cache, options, std::ref(active_clients)).detach();
        }
        (void)::close(listener);
        cache->stop();
        return EXIT_SUCCESS;
    } catch (const std::exception& exception) {
        std::cerr << "Error: " << exception.what() << '\n';
        usage(argv[0]);
        return EXIT_FAILURE;
    }
}
