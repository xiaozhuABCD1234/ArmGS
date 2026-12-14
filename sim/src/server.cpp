#include "armgs/sim/server.hpp"

#include "armgs/sim/base64.hpp"
#include "armgs/sim/schemas.hpp"

#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/signal_set.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>
#include <mujoco/mujoco.h>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace armgs::sim {
namespace {

namespace asio = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
using tcp = asio::ip::tcp;
using json = nlohmann::json;
namespace fs = std::filesystem;

constexpr int kChannelRobot = 1;
constexpr int kChannelJoints = 2;
constexpr int kChannelColor = 3;
constexpr int kChannelIntrinsics = 4;
constexpr int kChannelPoints = 5;
constexpr int kChannelPlan = 6;
constexpr int kChannelTf = 7;
constexpr int kChannelDepth = 8;
constexpr int kChannelPick = 9;

struct ChannelDef {
    int id;
    const char *topic;
    const char *schema_name;
    const char *schema_key;
};

const std::array<ChannelDef, 9> kChannels = {{
    {kChannelRobot, "/robot_description", "std_msgs/String", "String"},
    {kChannelJoints, "/joint_states", "sensor_msgs/JointState", "JointState"},
    {kChannelColor, "/armgs/color", "foxglove.CompressedImage", "CompressedImage"},
    {kChannelDepth, "/armgs/depth", "foxglove.RawImage", "RawImage"},
    {kChannelIntrinsics, "/armgs/intrinsics", "foxglove.CameraCalibration", "CameraCalibration"},
    {kChannelPick, "/armgs/pick", "armgs.PickMetadata", "PickMetadata"},
    {kChannelPoints, "/armgs/points", "foxglove.PointCloud", "PointCloud"},
    {kChannelPlan, "/armgs/plan", "foxglove.PointCloud", "PointCloud"},
    {kChannelTf, "/armgs/tf", "foxglove.FrameTransform", "FrameTransform"},
}};

struct HttpResponse {
    int status = 200;
    std::string content_type = "text/plain; charset=utf-8";
    std::string body;
    std::vector<std::pair<std::string, std::string>> headers;
};

json timestamp_json() {
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count();
    return {{"sec", ms / 1000}, {"nsec", (ms % 1000) * 1000000}};
}

std::vector<double> column_major(const Eigen::Matrix4d &matrix) {
    std::vector<double> out;
    out.reserve(16);
    for (int column = 0; column < 4; ++column)
        for (int row = 0; row < 4; ++row) out.push_back(matrix(row, column));
    return out;
}

// /armgs/depth 使用与真机桥接相同的 16UC1 小端约定；仿真深度以米存储，
// 这里量化到毫米。0 表示无效深度，与 G305 和点选面板的约定一致。
std::string depth_payload_json(const LiveFrame &live, const json &timestamp, int width, int height) {
    const std::size_t pixels = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    std::vector<unsigned char> raw(pixels * 2, 0);
    for (std::size_t i = 0; i < pixels && i < live.depth_m.size(); ++i) {
        const float z = live.depth_m[i];
        unsigned int mm = 0;
        if (z > 0.0f && std::isfinite(z)) {
            mm = static_cast<unsigned int>(std::min(65535.0, std::round(static_cast<double>(z) * 1000.0)));
        }
        raw[i * 2] = static_cast<unsigned char>(mm & 0xff);
        raw[i * 2 + 1] = static_cast<unsigned char>((mm >> 8) & 0xff);
    }
    return json{{"timestamp", timestamp},
                {"frame_id", "camera"},
                {"width", width},
                {"height", height},
                {"encoding", "16UC1"},
                {"step", width * 2},
                {"data", base64_encode(raw.data(), raw.size())}}
        .dump();
}

// 点选元数据与真机桥接保持同一 schema：wrist 为行主序（与 handeye.json
// 的 matrix 相同，target.json 会原样保存并回传 gs_orbit 比对），base_camera
// 为列主序（供点选面板的 gl-matrix transformMat4 使用）；mm_per_unit 把
// 深度原始值换算为毫米。文字坐标由点选面板按针孔模型计算。
std::string pick_payload_json(const LiveFrame &live, const json &state, const json &timestamp,
                              long long epoch_us) {
    std::vector<double> wrist;
    wrist.reserve(16);
    const auto &rows = state.at("calibration").at("matrix");
    for (int row = 0; row < 4; ++row)
        for (int column = 0; column < 4; ++column) wrist.push_back(rows.at(row).at(column).get<double>());
    const std::vector<double> base_camera = column_major(live.camera_optical);
    return json{{"timestamp", timestamp},
                {"mm_per_unit", 1.0},
                {"wrist", wrist},
                {"base_camera", base_camera},
                {"color_us", epoch_us},
                {"depth_us", epoch_us},
                {"host_us", epoch_us}}
        .dump();
}

std::string mime_type(const fs::path &path) {
    const std::string ext = path.extension().string();
    if (ext == ".html") return "text/html; charset=utf-8";
    if (ext == ".js" || ext == ".mjs") return "application/javascript; charset=utf-8";
    if (ext == ".css") return "text/css; charset=utf-8";
    if (ext == ".json" || ext == ".map") return "application/json";
    if (ext == ".wasm") return "application/wasm";
    if (ext == ".png") return "image/png";
    if (ext == ".jpg" || ext == ".jpeg") return "image/jpeg";
    if (ext == ".svg") return "image/svg+xml";
    if (ext == ".ico") return "image/x-icon";
    if (ext == ".dae") return "model/vnd.collada+xml";
    if (ext == ".stl") return "model/stl";
    if (ext == ".obj") return "text/plain";
    if (ext == ".woff2") return "font/woff2";
    if (ext == ".ttf") return "font/ttf";
    return "application/octet-stream";
}

bool read_binary(const fs::path &path, std::string &out) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    out.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    return true;
}

HttpResponse json_response(int status, const json &body) {
    HttpResponse r;
    r.status = status;
    r.content_type = "application/json; charset=utf-8";
    r.body = body.dump();
    return r;
}

HttpResponse error_response(int status, const std::string &message) {
    return json_response(status, {{"ok", false}, {"error", message}});
}

void add_cors(HttpResponse &r) {
    r.headers.emplace_back("Access-Control-Allow-Origin", "*");
    r.headers.emplace_back("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    r.headers.emplace_back("Access-Control-Allow-Headers", "Content-Type");
}

class Server;

// One Foxglove WebSocket client. All methods run on the single io_context thread.
class WsSession : public std::enable_shared_from_this<WsSession> {
  public:
    WsSession(tcp::socket socket, Server &server, std::string host,
              http::request<http::string_body> request)
        : ws_(std::move(socket)), server_(server), host_(std::move(host)), request_(std::move(request)) {
        sub_ids_.fill(-1);
    }

    void run();
    void send_message(int channel, const std::string &payload);
    void send_status(int level, const std::string &message);
    bool subscribed(int channel) const {
        return channel >= 0 && channel < static_cast<int>(sub_ids_.size()) && sub_ids_[channel] >= 0;
    }
    const std::string &host() const { return host_; }
    void close();

  private:
    void on_open();
    void do_read();
    void handle_text(const std::string &text);
    void enqueue(bool binary, std::string data);
    void write_next();

    struct Outgoing {
        bool binary;
        std::string data;
    };
    websocket::stream<tcp::socket> ws_;
    Server &server_;
    std::string host_;
    http::request<http::string_body> request_;
    beast::flat_buffer buffer_;
    std::deque<Outgoing> queue_;
    bool writing_ = false;
    bool closed_ = false;
    std::array<int, 10> sub_ids_{};
    std::unordered_map<int, int> sub_to_channel_;
};

class HttpSession : public std::enable_shared_from_this<HttpSession> {
  public:
    HttpSession(tcp::socket socket, Server &server) : socket_(std::move(socket)), server_(server) {}
    void run();

  private:
    void send(HttpResponse response);

    tcp::socket socket_;
    beast::flat_buffer buffer_;
    http::request<http::string_body> request_;
    Server &server_;
};

class Server {
  public:
    Server(Simulator &simulator, ServerOptions options)
        : sim_(simulator), options_(std::move(options)), acceptor_(ioc_), timer_(ioc_),
          signals_(ioc_, SIGINT, SIGTERM) {
        model_dir_ = fs::absolute(sim_.options().model_path).parent_path();
        web_dir_ = fs::absolute(options_.web_dir);
        std::string urdf;
        if (!read_binary(model_dir_ / "piper.urdf", urdf))
            throw std::runtime_error("找不到 URDF: " + (model_dir_ / "piper.urdf").string());
        urdf_template_ = std::move(urdf);
    }

    int run();
    void add_session(const std::shared_ptr<WsSession> &session) { sessions_.push_back(session); }
    void handle_http(const http::request<http::string_body> &request, tcp::socket &socket,
                     std::function<void(HttpResponse)> done);
    void on_subscribe(WsSession &session, int channel);
    void send_status(WsSession &session, int level, const std::string &message);
    std::string server_info_json() const;
    std::string advertise_json() const;
    std::string urdf_for(const std::string &host) const;

  private:
    void do_accept();
    void schedule_broadcast();
    void broadcast();
    void shutdown();
    std::vector<std::shared_ptr<WsSession>> active_sessions();
    HttpResponse route_http(const http::request<http::string_body> &request);
    HttpResponse serve_static(const fs::path &root, const std::string &relative);
    void broadcast_initial(WsSession &session, int channel);
    std::string build_points(const LiveFrame &live, const json &state) const;
    static json parse_params(const json &raw, const OrbitParams &fallback);

    Simulator &sim_;
    ServerOptions options_;
    fs::path model_dir_;
    fs::path web_dir_;
    std::string urdf_template_;
    asio::io_context ioc_;
    tcp::acceptor acceptor_;
    asio::steady_timer timer_;
    asio::signal_set signals_;
    std::vector<std::weak_ptr<WsSession>> sessions_;
    std::thread engine_;
    std::atomic<bool> engine_running_{false};
    uint64_t last_live_seq_ = 0;
    uint64_t last_plan_version_ = 0;
    bool plan_sent_ = false;
    std::chrono::steady_clock::time_point last_points_{};
    bool shutdown_ = false;
};

/* ------------------------------ WsSession ------------------------------ */

void WsSession::run() {
    ws_.set_option(websocket::stream_base::timeout::suggested(beast::role_type::server));
    std::string offered = std::string(request_[http::field::sec_websocket_protocol]);
    std::string selected;
    if (offered.find("foxglove.websocket.v1") != std::string::npos)
        selected = "foxglove.websocket.v1";
    ws_.set_option(websocket::stream_base::decorator([selected](websocket::response_type &res) {
        if (!selected.empty()) res.set(http::field::sec_websocket_protocol, selected);
    }));
    ws_.async_accept(std::move(request_), [self = shared_from_this()](beast::error_code ec) {
        if (ec) return;
        self->on_open();
    });
}

void WsSession::on_open() {
    enqueue(false, server_.server_info_json());
    enqueue(false, server_.advertise_json());
    do_read();
}

void WsSession::do_read() {
    ws_.async_read(buffer_, [self = shared_from_this()](beast::error_code ec, std::size_t) {
        if (ec) {
            self->closed_ = true;
            return;
        }
        std::string message = beast::buffers_to_string(self->buffer_.data());
        self->buffer_.clear();
        if (!self->ws_.got_binary()) self->handle_text(message);
        self->do_read();
    });
}

void WsSession::handle_text(const std::string &text) {
    json message = json::parse(text, nullptr, false);
    if (message.is_discarded() || !message.is_object()) return;
    const std::string op = message.value("op", "");
    if (op == "subscribe") {
        if (!message.contains("subscriptions") || !message["subscriptions"].is_array()) return;
        for (const auto &item : message["subscriptions"]) {
            if (!item.is_object()) continue;
            const int id = item.value("id", -1);
            const int channel = item.value("channelId", -1);
            if (id < 0) continue;
            if (channel < 1 || channel > 9) {
                send_status(1, "Channel " + std::to_string(channel) + " is not available");
                continue;
            }
            sub_ids_[channel] = id;
            sub_to_channel_[id] = channel;
            server_.on_subscribe(*this, channel);
        }
    } else if (op == "unsubscribe") {
        if (!message.contains("subscriptionIds") || !message["subscriptionIds"].is_array()) return;
        for (const auto &item : message["subscriptionIds"]) {
            if (!item.is_number_integer()) continue;
            const int id = item.get<int>();
            auto it = sub_to_channel_.find(id);
            if (it == sub_to_channel_.end()) continue;
            const int channel = it->second;
            if (channel >= 0 && channel < static_cast<int>(sub_ids_.size()) && sub_ids_[channel] == id)
                sub_ids_[channel] = -1;
            sub_to_channel_.erase(it);
        }
    } else if (op == "getParameters" || op == "setParameters" || op == "subscribeParameterUpdates" ||
               op == "unsubscribeParameterUpdates") {
        // Not advertised; ignore.
    }
}

void WsSession::send_message(int channel, const std::string &payload) {
    if (closed_ || !subscribed(channel)) return;
    const int subscription = sub_ids_[channel];
    const uint64_t now_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch())
            .count());
    std::string frame;
    frame.resize(1 + 4 + 8 + payload.size());
    frame[0] = static_cast<char>(1);  // MESSAGE_DATA
    const uint32_t sub = static_cast<uint32_t>(subscription);
    std::memcpy(&frame[1], &sub, 4);
    std::memcpy(&frame[5], &now_ns, 8);
    std::memcpy(&frame[13], payload.data(), payload.size());
    enqueue(true, std::move(frame));
}

void WsSession::send_status(int level, const std::string &message) {
    enqueue(false, json{{"op", "status"}, {"level", level}, {"message", message}}.dump());
}

void WsSession::enqueue(bool binary, std::string data) {
    if (closed_) return;
    queue_.push_back({binary, std::move(data)});
    if (!writing_) write_next();
}

void WsSession::write_next() {
    if (queue_.empty() || closed_) {
        writing_ = false;
        return;
    }
    writing_ = true;
    ws_.binary(queue_.front().binary);
    ws_.async_write(asio::buffer(queue_.front().data),
                    [self = shared_from_this()](beast::error_code ec, std::size_t) {
                        self->writing_ = false;
                        if (ec) {
                            self->closed_ = true;
                            return;
                        }
                        self->queue_.pop_front();
                        self->write_next();
                    });
}

void WsSession::close() {
    if (closed_) return;
    closed_ = true;
    beast::error_code ec;
    ws_.next_layer().shutdown(tcp::socket::shutdown_both, ec);
    ws_.next_layer().close(ec);
}

/* ------------------------------ HttpSession ------------------------------ */

void HttpSession::run() {
    http::async_read(socket_, buffer_, request_,
                     [self = shared_from_this()](beast::error_code ec, std::size_t) {
                         if (ec) return;
                         if (websocket::is_upgrade(self->request_)) {
                             std::string host = std::string(self->request_[http::field::host]);
                             auto session = std::make_shared<WsSession>(std::move(self->socket_), self->server_,
                                                                         std::move(host), std::move(self->request_));
                             self->server_.add_session(session);
                             session->run();
                             return;
                         }
                         self->server_.handle_http(self->request_, self->socket_,
                                                   [self](HttpResponse response) { self->send(std::move(response)); });
                     });
}

void HttpSession::send(HttpResponse response) {
    auto message = std::make_shared<http::response<http::string_body>>(
        static_cast<http::status>(response.status), request_.version());
    message->set(http::field::server, "armgs_sim");
    message->set(http::field::content_type, response.content_type);
    for (const auto &[key, value] : response.headers) message->set(key, value);
    message->keep_alive(false);
    message->body() = std::move(response.body);
    message->prepare_payload();
    http::async_write(socket_, *message,
                      [self = shared_from_this(), message](beast::error_code ec, std::size_t) {
                          beast::error_code ignored;
                          self->socket_.shutdown(tcp::socket::shutdown_send, ignored);
                      });
}

/* --------------------------------- Server --------------------------------- */

int Server::run() {
    beast::error_code ec;
    const auto address = asio::ip::make_address(options_.host, ec);
    if (ec) throw std::runtime_error("invalid listen address: " + options_.host);
    const tcp::endpoint endpoint(address, static_cast<unsigned short>(options_.port));
    acceptor_.open(endpoint.protocol(), ec);
    if (ec) throw std::runtime_error("open listener failed: " + ec.message());
    acceptor_.set_option(asio::socket_base::reuse_address(true), ec);
    acceptor_.bind(endpoint, ec);
    if (ec) throw std::runtime_error("bind " + options_.host + ":" + std::to_string(options_.port) + " failed: " + ec.message());
    acceptor_.listen(asio::socket_base::max_listen_connections, ec);
    if (ec) throw std::runtime_error("listen failed: " + ec.message());
    do_accept();
    schedule_broadcast();
    signals_.async_wait([this](beast::error_code ec, int) {
        if (!ec) shutdown();
    });
    engine_running_ = true;
    engine_ = std::thread([this] {
        while (engine_running_) {
            sim_.tick();
            std::this_thread::sleep_for(std::chrono::milliseconds(4));
        }
    });
    std::cout << "ArmGS MuJoCo simulation\n"
              << "  web host: http://" << options_.host << ":" << options_.port << "/\n"
              << "  foxglove: ws://" << options_.host << ":" << options_.port << "/\n"
              << "  rest:     http://" << options_.host << ":" << options_.port << "/api/state\n"
              << std::flush;
    ioc_.run();
    engine_running_ = false;
    if (engine_.joinable()) engine_.join();
    return 0;
}

void Server::shutdown() {
    if (shutdown_) return;
    shutdown_ = true;
    beast::error_code ec;
    acceptor_.close(ec);
    timer_.cancel();
    for (auto &session : active_sessions()) session->close();
    ioc_.stop();
}

void Server::do_accept() {
    acceptor_.async_accept([this](beast::error_code ec, tcp::socket socket) {
        if (ec) {
            if (ec != asio::error::operation_aborted) shutdown();
            return;
        }
        std::make_shared<HttpSession>(std::move(socket), *this)->run();
        do_accept();
    });
}

std::vector<std::shared_ptr<WsSession>> Server::active_sessions() {
    std::vector<std::shared_ptr<WsSession>> out;
    for (auto it = sessions_.begin(); it != sessions_.end();) {
        if (auto session = it->lock()) {
            out.push_back(std::move(session));
            ++it;
        } else {
            it = sessions_.erase(it);
        }
    }
    return out;
}

void Server::schedule_broadcast() {
    // 20 Hz 让 URDF 关节角在 3D 面板中接近连续运动；相机、点云与轨迹仍按各自
    // 的节流条件发布，不会因为提高节拍而重复发送大消息。
    timer_.expires_after(std::chrono::milliseconds(50));
    timer_.async_wait([this](beast::error_code ec) {
        if (ec) return;
        broadcast();
        schedule_broadcast();
    });
}

std::string Server::server_info_json() const {
    return json{{"op", "serverInfo"},
                {"name", "ArmGS MuJoCo Sim"},
                {"capabilities", json::array()},
                {"supportedEncodings", {"json"}},
                {"metadata", {{"source", "armgs_sim"}, {"robot", "AgileX PiPER"}}},
                {"sessionId", "armgs-sim-" + std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(
                                                               std::chrono::system_clock::now().time_since_epoch())
                                                               .count())}}
        .dump();
}

std::string Server::advertise_json() const {
    json channels = json::array();
    for (const auto &ch : kChannels) {
        channels.push_back({{"id", ch.id},
                            {"topic", ch.topic},
                            {"encoding", "json"},
                            {"schemaName", ch.schema_name},
                            {"schema", schema_for(ch.schema_key)},
                            {"schemaEncoding", "jsonschema"}});
    }
    return json{{"op", "advertise"}, {"channels", channels}}.dump();
}

std::string Server::urdf_for(const std::string &host) const {
    const std::string base = "http://" + (host.empty() ? ("127.0.0.1:" + std::to_string(options_.port)) : host);
    std::string out = urdf_template_;
    const std::string from = "package://agx_arm_description/agx_arm_urdf/";
    const std::string to = base + "/model/agx_arm_urdf/";
    std::size_t pos = 0;
    while ((pos = out.find(from, pos)) != std::string::npos) {
        out.replace(pos, from.size(), to);
        pos += to.size();
    }
    return out;
}

void Server::on_subscribe(WsSession &session, int channel) {
    broadcast_initial(session, channel);
}

void Server::broadcast_initial(WsSession &session, int channel) {
    const auto ts = timestamp_json();
    if (channel == kChannelRobot) {
        session.send_message(channel, json{{"data", urdf_for(session.host())}}.dump());
    } else if (channel == kChannelIntrinsics) {
        json intrinsics = sim_.intrinsics_json();
        intrinsics["timestamp"] = ts;
        intrinsics["frame_id"] = "camera";
        session.send_message(channel, intrinsics.dump());
    } else if (channel == kChannelPlan) {
        json points = sim_.plan_points_json();
        points["timestamp"] = ts;
        session.send_message(channel, points.dump());
    } else if (channel == kChannelJoints || channel == kChannelColor || channel == kChannelTf ||
               channel == kChannelPoints) {
        // Delivered by the next broadcast tick (<= 100 ms).
    }
}

void Server::send_status(WsSession &session, int level, const std::string &message) {
    session.send_status(level, message);
}

std::string Server::build_points(const LiveFrame &live, const json &state) const {
    const int width = state["camera"]["width"].get<int>();
    const int height = state["camera"]["height"].get<int>();
    const double fx = state["camera"]["fx"].get<double>();
    const double fy = state["camera"]["fy"].get<double>();
    const double cx = state["camera"]["cx"].get<double>();
    const double cy = state["camera"]["cy"].get<double>();
    const int stride = 3;
    const Eigen::Matrix3d rotation = live.camera_optical.block<3, 3>(0, 0);
    const Eigen::Vector3d translation = live.camera_optical.block<3, 1>(0, 3);
    std::vector<unsigned char> bytes;
    bytes.reserve(static_cast<std::size_t>((width / stride) * (height / stride)) * 16);
    for (int v = 0; v < height; v += stride) {
        for (int u = 0; u < width; u += stride) {
            const std::size_t pixel = static_cast<std::size_t>(v) * width + u;
            const float z = live.depth_m[pixel];
            if (!(z >= 0.05f && z <= 3.0f)) continue;
            const double x = (u - cx) * z / fx;
            const double y = (v - cy) * z / fy;
            const Eigen::Vector3d p = rotation * Eigen::Vector3d(x, y, z) + translation;
            const float xyz[3] = {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())};
            const unsigned char *rgb = live.rgb.data() + pixel * 3;
            unsigned char record[16];
            std::memcpy(record, xyz, 12);
            record[12] = rgb[0];
            record[13] = rgb[1];
            record[14] = rgb[2];
            record[15] = 255;
            bytes.insert(bytes.end(), record, record + 16);
        }
    }
    const int FLOAT32 = 7, UINT8 = 1;
    return json{{"frame_id", "base"},
                {"pose", {{"position", {{"x", 0}, {"y", 0}, {"z", 0}}},
                          {"orientation", {{"x", 0}, {"y", 0}, {"z", 0}, {"w", 1}}}}},
                {"point_stride", 16},
                {"fields", {{{"name", "x"}, {"offset", 0}, {"type", FLOAT32}},
                            {{"name", "y"}, {"offset", 4}, {"type", FLOAT32}},
                            {{"name", "z"}, {"offset", 8}, {"type", FLOAT32}},
                            {{"name", "red"}, {"offset", 12}, {"type", UINT8}},
                            {{"name", "green"}, {"offset", 13}, {"type", UINT8}},
                            {{"name", "blue"}, {"offset", 14}, {"type", UINT8}},
                            {{"name", "alpha"}, {"offset", 15}, {"type", UINT8}}}},
                {"data", base64_encode(bytes.data(), bytes.size())}}
        .dump();
}

void Server::broadcast() {
    auto sessions = active_sessions();
    if (sessions.empty()) return;
    const auto state = sim_.state_json();
    const auto live = sim_.live();
    const auto ts = timestamp_json();
    const auto now = std::chrono::steady_clock::now();

    std::string color_payload, depth_payload, pick_payload, intrinsics_payload, tf_payload;
    std::string joints_payload, points_payload, plan_payload;
    bool have_image = false, have_plan = false, have_points = false;
    const long long epoch_us = std::chrono::duration_cast<std::chrono::microseconds>(
                                   std::chrono::system_clock::now().time_since_epoch())
                                   .count();

    if (live && live->seq != last_live_seq_) {
        color_payload = json{{"timestamp", ts},
                             {"frame_id", "camera"},
                             {"format", "jpeg"},
                             {"data", base64_encode(live->jpeg.data(), live->jpeg.size())}}
                            .dump();
        const int width = state["camera"]["width"].get<int>();
        const int height = state["camera"]["height"].get<int>();
        depth_payload = depth_payload_json(*live, ts, width, height);
        pick_payload = pick_payload_json(*live, state, ts, epoch_us);
        json intrinsics = sim_.intrinsics_json();
        intrinsics["timestamp"] = ts;
        intrinsics["frame_id"] = "camera";
        intrinsics_payload = intrinsics.dump();
        const Eigen::Matrix3d rotation = live->camera_optical.block<3, 3>(0, 0);
        const Eigen::Vector3d translation = live->camera_optical.block<3, 1>(0, 3);
        Eigen::Quaterniond q(rotation);
        q.normalize();
        tf_payload = json{{"timestamp", ts},
                          {"parent_frame_id", "base"},
                          {"child_frame_id", "camera"},
                          {"translation", {{"x", translation.x()}, {"y", translation.y()}, {"z", translation.z()}}},
                          {"rotation", {{"x", q.x()}, {"y", q.y()}, {"z", q.z()}, {"w", q.w()}}}}
                         .dump();
        last_live_seq_ = live->seq;
        have_image = true;
    }

    const auto &joints = state["robot"]["joints_rad"];
    joints_payload = json{{"timestamp", ts},
                          {"name", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"}},
                          {"position", joints},
                          {"velocity", {0, 0, 0, 0, 0, 0}},
                          {"effort", {0, 0, 0, 0, 0, 0}}}
                         .dump();

    const uint64_t plan_version = sim_.plan_version();
    if (!plan_sent_ || plan_version != last_plan_version_) {
        json points = sim_.plan_points_json();
        points["timestamp"] = ts;
        plan_payload = points.dump();
        last_plan_version_ = plan_version;
        plan_sent_ = true;
        have_plan = true;
    }

    if (live && now - last_points_ >= std::chrono::milliseconds(480)) {
        bool any = false;
        for (const auto &session : sessions) any = any || session->subscribed(kChannelPoints);
        if (any) {
            json points = json::parse(build_points(*live, state));
            points["timestamp"] = ts;
            points_payload = points.dump();
            last_points_ = now;
            have_points = true;
        }
    }

    for (const auto &session : sessions) {
        if (have_image) {
            if (session->subscribed(kChannelColor)) session->send_message(kChannelColor, color_payload);
            if (session->subscribed(kChannelDepth)) session->send_message(kChannelDepth, depth_payload);
            if (session->subscribed(kChannelPick)) session->send_message(kChannelPick, pick_payload);
            if (session->subscribed(kChannelIntrinsics)) session->send_message(kChannelIntrinsics, intrinsics_payload);
            if (session->subscribed(kChannelTf)) session->send_message(kChannelTf, tf_payload);
        }
        if (session->subscribed(kChannelJoints)) session->send_message(kChannelJoints, joints_payload);
        if (have_plan && session->subscribed(kChannelPlan)) session->send_message(kChannelPlan, plan_payload);
        if (have_points && session->subscribed(kChannelPoints)) session->send_message(kChannelPoints, points_payload);
    }
}

json Server::parse_params(const json &raw, const OrbitParams &fallback) {
    OrbitParams p = fallback;
    if (!raw.is_object()) return {{"error", "params 必须是对象"}};
    if (raw.contains("center_m")) {
        const auto &c = raw["center_m"];
        if (!c.is_array() || c.size() != 3) return {{"error", "center_m 需要 3 个数字"}};
        p.center = Eigen::Vector3d(c[0].get<double>(), c[1].get<double>(), c[2].get<double>());
    }
    if (raw.contains("radius_m")) p.radius = raw["radius_m"].get<double>();
    if (raw.contains("count")) p.count = raw["count"].get<unsigned>();
    if (raw.contains("start_deg")) p.start = raw["start_deg"].get<double>();
    if (raw.contains("sweep_deg")) p.sweep = raw["sweep_deg"].get<double>();
    if (raw.contains("roll_deg")) p.roll = raw["roll_deg"].get<double>();
    if (raw.contains("elevations_deg")) {
        const auto &e = raw["elevations_deg"];
        if (!e.is_array() || e.empty()) return {{"error", "elevations_deg 需要非空数组"}};
        p.elevations.clear();
        for (const auto &item : e) p.elevations.push_back(item.get<double>());
    }
    return {{"orbit", {{"center_m", {p.center.x(), p.center.y(), p.center.z()}},
                       {"radius_m", p.radius},
                       {"count", p.count},
                       {"start_deg", p.start},
                       {"sweep_deg", p.sweep},
                       {"elevations_deg", p.elevations},
                       {"roll_deg", p.roll}}}};
}

void Server::handle_http(const http::request<http::string_body> &request, tcp::socket &,
                         std::function<void(HttpResponse)> done) {
    HttpResponse response;
    try {
        response = route_http(request);
    } catch (const std::exception &e) {
        response = error_response(500, std::string("服务器内部错误：") + e.what());
        add_cors(response);
    }
    done(std::move(response));
}

HttpResponse Server::serve_static(const fs::path &root, const std::string &relative) {
    std::error_code ec;
    const fs::path canonical_root = fs::weakly_canonical(root, ec);
    if (ec || !fs::exists(canonical_root)) return error_response(404, "静态目录不存在");
    std::string rel = relative;
    while (!rel.empty() && rel.front() == '/') rel.erase(rel.begin());
    if (rel.empty() || rel.back() == '/') rel += "index.html";
    if (rel.find("..") != std::string::npos) return error_response(400, "非法路径");
    fs::path candidate = fs::weakly_canonical(canonical_root / rel, ec);
    if (ec || !fs::exists(candidate) || fs::is_directory(candidate)) return error_response(404, "Not found");
    const std::string root_str = canonical_root.string();
    const std::string path_str = candidate.string();
    if (path_str.compare(0, root_str.size(), root_str) != 0) return error_response(400, "非法路径");
    std::string body;
    if (!read_binary(candidate, body)) return error_response(404, "Not found");
    HttpResponse response;
    response.status = 200;
    response.content_type = mime_type(candidate);
    response.body = std::move(body);
    if (candidate.extension() == ".html") response.headers.emplace_back("Cache-Control", "no-cache");
    return response;
}

HttpResponse Server::route_http(const http::request<http::string_body> &request) {
    const std::string method = std::string(request.method_string());
    std::string target(request.target());
    const auto query_pos = target.find('?');
    if (query_pos != std::string::npos) target = target.substr(0, query_pos);

    if (method == "OPTIONS") {
        HttpResponse response;
        response.status = 204;
        response.content_type = "text/plain";
        add_cors(response);
        return response;
    }

    if (target == "/api/health") {
        auto response = json_response(200, {{"ok", true}, {"service", "armgs_sim"}, {"mujoco", mj_versionString()}});
        add_cors(response);
        return response;
    }
    if (target == "/api/state" && method == "GET") {
        auto response = json_response(200, sim_.state_json());
        add_cors(response);
        return response;
    }
    if (target == "/api/camera.jpg" && method == "GET") {
        auto live = sim_.live();
        if (!live || live->jpeg.empty()) return error_response(503, "相机画面尚未就绪");
        HttpResponse response;
        response.status = 200;
        response.content_type = "image/jpeg";
        response.body.assign(reinterpret_cast<const char *>(live->jpeg.data()), live->jpeg.size());
        response.headers.emplace_back("Cache-Control", "no-store");
        add_cors(response);
        return response;
    }
    if (target.rfind("/api/views/", 0) == 0 && method == "GET") {
        std::string name = target.substr(std::string("/api/views/").size());
        if (name.size() > 4 && name.substr(name.size() - 4) == ".jpg") name.resize(name.size() - 4);
        if (name.empty() || name.find_first_not_of("0123456789") != std::string::npos)
            return error_response(400, "视角编号无效");
        unsigned index = 0;
        try {
            index = static_cast<unsigned>(std::stoul(name));
        } catch (...) {
            return error_response(400, "视角编号无效");
        }
        std::vector<unsigned char> jpeg;
        if (!sim_.view_jpeg(index, jpeg)) return error_response(404, "视角尚未保存");
        HttpResponse response;
        response.status = 200;
        response.content_type = "image/jpeg";
        response.body.assign(reinterpret_cast<const char *>(jpeg.data()), jpeg.size());
        add_cors(response);
        return response;
    }
    if (target == "/api/dataset/transforms.json" && method == "GET") {
        const std::string text = sim_.transforms_json();
        if (text.empty()) return error_response(404, "尚未导出 transforms.json");
        HttpResponse response;
        response.status = 200;
        response.content_type = "application/json; charset=utf-8";
        response.body = text;
        add_cors(response);
        return response;
    }
    if (target == "/api/command" && method == "POST") {
        json body = json::parse(request.body(), nullptr, false);
        if (body.is_discarded() || !body.is_object()) return error_response(400, "请求体必须是 JSON 对象");
        const std::string cmd = body.value("cmd", "");
        std::string error;
        std::string message;
        if (cmd == "plan") {
            const OrbitParams fallback{};
            json parsed = parse_params(body.value("params", json::object()), fallback);
            if (parsed.contains("error")) return error_response(400, parsed["error"].get<std::string>());
            const auto &o = parsed["orbit"];
            OrbitParams params;
            params.center = Eigen::Vector3d(o["center_m"][0].get<double>(), o["center_m"][1].get<double>(),
                                            o["center_m"][2].get<double>());
            params.radius = o["radius_m"].get<double>();
            params.count = o["count"].get<unsigned>();
            params.start = o["start_deg"].get<double>();
            params.sweep = o["sweep_deg"].get<double>();
            params.elevations = o["elevations_deg"].get<std::vector<double>>();
            params.roll = o["roll_deg"].get<double>();
            error = sim_.set_plan(params);
            message = "轨迹已规划";
        } else if (cmd == "start") {
            error = sim_.start();
            message = "开始自动采集";
        } else if (cmd == "pause") {
            sim_.pause();
            message = "已暂停";
        } else if (cmd == "resume") {
            sim_.resume();
            message = "继续采集";
        } else if (cmd == "stop") {
            sim_.stop();
            message = "已停止采集";
        } else if (cmd == "home") {
            error = sim_.home();
            message = "回零中";
        } else if (cmd == "reset") {
            sim_.reset();
            message = "已复位";
        } else if (cmd == "jog") {
            const auto &raw = body.value("joints_rad", json::array());
            if (!raw.is_array() || raw.size() != 6) return error_response(400, "joints_rad 需要 6 个数字");
            Joints joints;
            for (int i = 0; i < 6; ++i) joints[i] = raw[i].get<double>();
            error = sim_.jog(joints);
            message = "手动摆位";
        } else {
            return error_response(400, "未知命令：" + cmd);
        }
        auto response = error.empty() ? json_response(200, {{"ok", true}, {"message", message}})
                                      : error_response(400, error);
        add_cors(response);
        return response;
    }

    HttpResponse response;
    if (target.rfind("/model/", 0) == 0) {
        response = serve_static(model_dir_, target.substr(std::string("/model/").size()));
        add_cors(response);
        return response;
    }
    if (method == "GET") {
        return serve_static(web_dir_, target == "/" ? "index.html" : target);
    }
    return error_response(405, "Method not allowed");
}

} // namespace

int run_server(Simulator &simulator, const ServerOptions &options) {
    Server server(simulator, options);
    return server.run();
}

} // namespace armgs::sim
