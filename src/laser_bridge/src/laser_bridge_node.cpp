#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nlohmann/json.hpp>

#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using json = nlohmann::json;

class SeerLaserBridgeNode : public rclcpp::Node {
public:
    SeerLaserBridgeNode() : Node("seer_laser_bridge_node"), sequence_(0) {
        // 声明与获取配置参数
        this->declare_parameter("robot_ip", "192.168.1.3");
        this->declare_parameter("robot_port", 19204);
        this->declare_parameter("publish_rate_hz", 15.0);
        this->declare_parameter("target_laser_idx", 0);
        this->declare_parameter("main_topic_name", "scan");
        // 每路雷达的独立坐标系模板, {idx} 会替换为通道号:
        // 例如 laser_{idx}_link -> laser_0_link / laser_1_link
        this->declare_parameter("frame_id_template", "laser_{idx}_link");
        this->declare_parameter("min_range", 0.05);
        this->declare_parameter("max_range", 20.0);
        // 分通道 scan_<idx> 同时供融合节点订阅; 关闭时只发主 scan, 省一份整帧序列化
        this->declare_parameter("publish_per_laser", true);
        // 网络超时全部可配置, 方便不同底盘/现场网络调优
        this->declare_parameter("connect_timeout_ms", 200);
        this->declare_parameter("send_timeout_ms", 500);
        this->declare_parameter("recv_timeout_ms", 500);
        this->declare_parameter("frame_timeout_ms", 1000);
        this->declare_parameter("reconnect_delay_ms", 500);

        robot_ip_ = this->get_parameter("robot_ip").as_string();
        robot_port_ = static_cast<int>(this->get_parameter("robot_port").as_int());
        double rate_hz = this->get_parameter("publish_rate_hz").as_double();
        target_idx_ = static_cast<int>(
            this->get_parameter("target_laser_idx").as_int());
        main_topic_ = this->get_parameter("main_topic_name").as_string();
        frame_id_template_ = this->get_parameter("frame_id_template").as_string();
        min_range_limit_ = this->get_parameter("min_range").as_double();
        max_range_limit_ = this->get_parameter("max_range").as_double();
        publish_per_laser_ = this->get_parameter("publish_per_laser").as_bool();
        connect_timeout_ms_ = std::max(
            1, static_cast<int>(this->get_parameter("connect_timeout_ms").as_int()));
        send_timeout_ms_ = std::max(
            1, static_cast<int>(this->get_parameter("send_timeout_ms").as_int()));
        recv_timeout_ms_ = std::max(
            1, static_cast<int>(this->get_parameter("recv_timeout_ms").as_int()));
        frame_timeout_ms_ = std::max(
            recv_timeout_ms_,
            static_cast<int>(this->get_parameter("frame_timeout_ms").as_int()));
        reconnect_delay_ms_ = std::max(
            1, static_cast<int>(this->get_parameter("reconnect_delay_ms").as_int()));
        rate_hz_ = std::max(1.0, rate_hz);

        // API 1009 请求帧恒定(载荷 "{}"), 每帧只改序号的 2 个字节
        request_packet_.fill(0);
        request_packet_[0] = MAGIC;
        request_packet_[1] = VERSION;
        request_packet_[7] = 2; // payload_len = 2
        request_packet_[8] = (API_QUERY_LASER >> 8) & 0xFF;
        request_packet_[9] = API_QUERY_LASER & 0xFF;
        request_packet_[HEADER_SIZE] = '{';
        request_packet_[HEADER_SIZE + 1] = '}';

        // 创建用于反光贴检测节点订阅的 /scan 话题
        main_scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
            main_topic_, rclcpp::SensorDataQoS());

        // 发布定时器只负责把 RX 线程准备好的最新帧发出去;
        // 定时器频率取请求频率的 2 倍以降低发布延迟, 重复帧由序号去重。
        const double timer_hz = std::max(rate_hz_ * 2.0, 1.0);
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0 / timer_hz),
            std::bind(&SeerLaserBridgeNode::publishLatest, this));

        running_.store(true);
        rx_thread_ = std::thread(&SeerLaserBridgeNode::rxLoop, this);

        RCLCPP_INFO(this->get_logger(),
                    "SEER 激光雷达桥接启动: 底盘 [%s:%d], 采集频率: %.1f Hz, 主输出通道: #%d -> '%s', 坐标系模板: '%s', 分通道: %s, 超时(ms): connect=%d send=%d recv=%d frame=%d",
                    robot_ip_.c_str(), robot_port_, rate_hz_, target_idx_, main_topic_.c_str(),
                    frame_id_template_.empty() ? "<laser_<idx>_link>" : frame_id_template_.c_str(),
                    publish_per_laser_ ? "ON" : "OFF",
                    connect_timeout_ms_, send_timeout_ms_, recv_timeout_ms_, frame_timeout_ms_);
    }

    ~SeerLaserBridgeNode() override {
        running_.store(false);
        if (rx_thread_.joinable()) {
            rx_thread_.join();
        }
        disconnect();
    }

private:
    // Netprotocol 通信协议参数
    static constexpr uint8_t MAGIC = 0x5A;
    static constexpr uint8_t VERSION = 0x01;
    static constexpr size_t HEADER_SIZE = 16;
    static constexpr uint16_t API_QUERY_LASER = 1009;
    // 响应体上限: 正常一帧点云远小于此, 防止网络字段异常导致超大内存申请
    static constexpr uint32_t kMaxBodyLen = 4 * 1024 * 1024;

    // 一帧解析结果: 每路雷达一个 scan, valid 标记该通道本帧是否有数据
    struct LaserFrame {
        std::vector<sensor_msgs::msg::LaserScan> scans;
        std::vector<uint8_t> valid;
    };

    std::string robot_ip_;
    int robot_port_;
    int target_idx_;
    std::string main_topic_;
    std::string frame_id_template_;
    std::vector<std::string> frame_ids_; // 每通道坐标系缓存, 仅 RX 线程访问
    double min_range_limit_;
    double max_range_limit_;
    double rate_hz_ = 15.0;
    uint16_t sequence_;
    bool first_connected_ = false;
    bool publish_per_laser_ = false;
    int sock_ = -1; // 长连接 socket, -1 表示未连接; 仅 RX 线程/析构访问

    int connect_timeout_ms_ = 200;
    int send_timeout_ms_ = 500;
    int recv_timeout_ms_ = 500;
    int frame_timeout_ms_ = 1000;
    int reconnect_delay_ms_ = 500;

    std::atomic<bool> running_{false};
    std::thread rx_thread_;

    // RX 线程写, ROS 定时器读
    std::mutex frame_mutex_;
    std::shared_ptr<const LaserFrame> latest_frame_;
    uint64_t latest_seq_ = 0;
    uint64_t published_seq_ = 0;

    // ---- 跨帧复用的缓冲区, 仅 RX 线程访问 ----
    std::array<uint8_t, HEADER_SIZE + 2> request_packet_{}; // 固定 API 1009 请求帧
    std::vector<uint8_t> body_;                              // 响应体

    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr main_scan_pub_;
    std::vector<rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr> multi_scan_pubs_;
    rclcpp::TimerBase::SharedPtr timer_;

    void disconnect() {
        if (sock_ >= 0) {
            close(sock_);
            sock_ = -1;
        }
    }

    static int msUntil(std::chrono::steady_clock::time_point deadline) {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();
        return remaining > 0 ? static_cast<int>(remaining) : 0;
    }

    void sleepFor(int milliseconds) {
        int remaining = milliseconds;
        while (remaining > 0 && running_.load()) {
            const int chunk = std::min(remaining, 50);
            std::this_thread::sleep_for(std::chrono::milliseconds(chunk));
            remaining -= chunk;
        }
    }

    // 返回 1=事件就绪, 0=超时, -1=错误/挂断
    int pollWait(int fd, short events, int timeout_ms) {
        pollfd pfd{};
        pfd.fd = fd;
        pfd.events = events;
        int ret;
        do {
            ret = poll(&pfd, 1, timeout_ms);
        } while (ret < 0 && errno == EINTR && running_.load());
        if (ret <= 0) {
            return ret;
        }
        if (pfd.revents & events) {
            return 1;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            return -1;
        }
        return 0;
    }

    // 长连接: 只在未连接/断线时建连。非阻塞 connect + poll 限时,
    // 避免底盘 IP 不通时 connect 阻塞几十秒。
    bool ensureConnected() {
        if (sock_ >= 0) return true;

        if (robot_port_ <= 0 || robot_port_ > 65535) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                 "非法底盘端口: %d", robot_port_);
            return false;
        }

        int sock = socket(AF_INET, SOCK_STREAM, 0);
        if (sock < 0) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "创建 Socket 描述符失败");
            return false;
        }

        int nodelay = 1;
        setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

        sockaddr_in server_addr{};
        server_addr.sin_family = AF_INET;
        server_addr.sin_port = htons(static_cast<uint16_t>(robot_port_));
        if (inet_pton(AF_INET, robot_ip_.c_str(), &server_addr.sin_addr) != 1) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                 "非法底盘 IP 地址: %s", robot_ip_.c_str());
            close(sock);
            return false;
        }

        const int flags = fcntl(sock, F_GETFL, 0);
        if (flags < 0 || fcntl(sock, F_SETFL, flags | O_NONBLOCK) < 0) {
            close(sock);
            return false;
        }

        int ret = connect(sock, reinterpret_cast<struct sockaddr*>(&server_addr),
                          sizeof(server_addr));
        bool ok = (ret == 0);
        if (!ok && errno == EINPROGRESS) {
            const int pr = pollWait(sock, POLLOUT, connect_timeout_ms_);
            if (pr > 0) {
                int so_error = 0;
                socklen_t len = sizeof(so_error);
                if (getsockopt(sock, SOL_SOCKET, SO_ERROR, &so_error, &len) == 0) {
                    ok = (so_error == 0);
                }
            }
        }

        if (!ok) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                 "无法连接底盘状态端口: %s:%d (拨号超时 %d ms)",
                                 robot_ip_.c_str(), robot_port_, connect_timeout_ms_);
            close(sock);
            return false;
        }

        sock_ = sock;
        if (!first_connected_) {
            RCLCPP_INFO(this->get_logger(),
                        "已成功连接底盘激光数据端口: %s:%d",
                        robot_ip_.c_str(), robot_port_);
            first_connected_ = true;
        } else {
            RCLCPP_INFO(this->get_logger(),
                        "已重新连接底盘激光数据端口: %s:%d",
                        robot_ip_.c_str(), robot_port_);
        }
        return true;
    }

    bool sendAll(int sock, const uint8_t* buffer, size_t length) {
        size_t sent = 0;
        const auto deadline = std::chrono::steady_clock::now()
                              + std::chrono::milliseconds(send_timeout_ms_);
        while (sent < length && running_.load()) {
            const ssize_t ret = send(sock, buffer + sent, length - sent, 0);
            if (ret > 0) {
                sent += static_cast<size_t>(ret);
                continue;
            }
            if (ret < 0 && errno == EINTR) {
                continue;
            }
            if (ret < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                const int remaining = msUntil(deadline);
                if (remaining <= 0 || pollWait(sock, POLLOUT, remaining) <= 0) {
                    return false;
                }
                continue;
            }
            return false;
        }
        return sent == length;
    }

    bool recvExact(int sock, uint8_t* buffer, size_t length,
                   std::chrono::steady_clock::time_point deadline) {
        size_t received = 0;
        while (received < length && running_.load()) {
            const ssize_t ret = recv(sock, buffer + received, length - received, 0);
            if (ret > 0) {
                received += static_cast<size_t>(ret);
                continue;
            }
            if (ret == 0) {
                return false;
            }
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                const int remaining = msUntil(deadline);
                if (remaining <= 0) {
                    return false;
                }
                // recv_timeout_ms 是单次等待上限, 防止慢速滴流长期占用连接。
                const int wait = std::min(remaining, recv_timeout_ms_);
                if (pollWait(sock, POLLIN, wait) <= 0) {
                    return false;
                }
                continue;
            }
            return false;
        }
        return received == length;
    }

    std::string buildFrameId(size_t idx) const {
        if (frame_id_template_.empty()) {
            return "laser_" + std::to_string(idx) + "_link";
        }
        std::string frame = frame_id_template_;
        const std::string token = "{idx}";
        const auto pos = frame.find(token);
        if (pos != std::string::npos) {
            frame.replace(pos, token.size(), std::to_string(idx));
        }
        return frame;
    }

    // 通道坐标系固定, 只在首次遇到该通道时构造一次, 避免每帧做字符串拼接。
    const std::string& frameIdFor(size_t idx) {
        if (idx >= frame_ids_.size()) {
            frame_ids_.resize(idx + 1);
        }
        std::string& frame = frame_ids_[idx];
        if (frame.empty()) {
            frame = buildFrameId(idx);
        }
        return frame;
    }

    void storeFrame(std::shared_ptr<const LaserFrame> frame) {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        latest_frame_ = std::move(frame);
        ++latest_seq_;
    }

    // API 1009 响应是固定 schema 的 JSON。这里用 SAX 流式解析, 直接填充 LaserScan,
    // 不再为每个 beams 元素建立 nlohmann DOM, 显著降低每帧分配与 CPU。
    // 字段名、默认值、坐标系与距离过滤规则与原有 DOM 解析完全一致。
    struct LaserSaxHandler : public json::json_sax_t {
        enum class Ctx { Root, Lasers, Laser, DeviceInfo, Beams, Beam, Ignored };

        explicit LaserSaxHandler(SeerLaserBridgeNode& node)
            : node_(node), frame_(std::make_shared<LaserFrame>()) {
            // 同一响应帧内所有雷达共用同一时间戳, 便于下游按时间同步。
            frame_stamp_ = node_.now();
        }

        bool null() override { return true; }

        bool boolean(bool val) override {
            if (!ctx_.empty() && ctx_.back() == Ctx::Beam && key_ == "valid") {
                beam_valid_ = val;
            }
            return true;
        }

        bool number_integer(number_integer_t val) override {
            setNumber(static_cast<double>(val));
            return true;
        }

        bool number_unsigned(number_unsigned_t val) override {
            setNumber(static_cast<double>(val));
            return true;
        }

        bool number_float(number_float_t val, const string_t&) override {
            setNumber(static_cast<double>(val));
            return true;
        }

        bool string(string_t&) override { return true; }
        bool binary(binary_t&) override { return true; }

        bool start_object(std::size_t) override {
            if (ctx_.empty()) {
                ctx_.push_back(Ctx::Root);
                return true;
            }
            const Ctx parent = ctx_.back();
            if (parent == Ctx::Lasers) {
                beginLaser();
                ctx_.push_back(Ctx::Laser);
            } else if (parent == Ctx::Laser && key_ == "device_info") {
                ctx_.push_back(Ctx::DeviceInfo);
            } else if (parent == Ctx::Beams) {
                beginBeam();
                ctx_.push_back(Ctx::Beam);
            } else {
                ctx_.push_back(Ctx::Ignored);
            }
            return true;
        }

        bool key(string_t& val) override {
            key_ = val;
            return true;
        }

        bool end_object() override {
            if (!ctx_.empty()) {
                const Ctx ctx = ctx_.back();
                if (ctx == Ctx::Beam) {
                    commitBeam();
                } else if (ctx == Ctx::Laser) {
                    endLaser();
                }
                ctx_.pop_back();
            }
            return true;
        }

        bool start_array(std::size_t) override {
            if (!ctx_.empty() && ctx_.back() == Ctx::Root && key_ == "lasers") {
                saw_lasers_ = true;
                ctx_.push_back(Ctx::Lasers);
            } else if (!ctx_.empty() && ctx_.back() == Ctx::Laser &&
                       key_ == "beams") {
                ctx_.push_back(Ctx::Beams);
            } else {
                ctx_.push_back(Ctx::Ignored);
            }
            return true;
        }

        bool end_array() override {
            if (!ctx_.empty()) {
                ctx_.pop_back();
            }
            return true;
        }

        bool parse_error(std::size_t, const std::string&,
                         const nlohmann::detail::exception& ex) override {
            RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                                  "JSON 点云解析异常: %s", ex.what());
            return false;
        }

        double retCode() const { return ret_code_; }
        bool sawLasers() const { return saw_lasers_; }
        std::shared_ptr<LaserFrame> takeFrame() { return std::move(frame_); }

    private:
        void setNumber(double val) {
            if (ctx_.empty()) return;
            switch (ctx_.back()) {
                case Ctx::Root:
                    if (key_ == "ret_code") ret_code_ = val;
                    break;
                case Ctx::DeviceInfo:
                    if (key_ == "min_angle") {
                        dev_min_angle_ = val;
                    } else if (key_ == "max_angle") {
                        dev_max_angle_ = val;
                    } else if (key_ == "frequency") {
                        dev_frequency_ = val;
                    }
                    break;
                case Ctx::Beam:
                    if (key_ == "dist") {
                        beam_dist_ = val;
                    } else if (key_ == "rssi") {
                        beam_rssi_ = val;
                    } else if (key_ == "valid") {
                        beam_valid_ = (val != 0.0);
                    }
                    break;
                default:
                    break;
            }
        }

        void beginLaser() {
            scan_ = sensor_msgs::msg::LaserScan();
            scan_.header.stamp = frame_stamp_;
            // 每路雷达使用独立坐标系, 屏蔽控制器下发的厂商坐标系名
            scan_.header.frame_id = node_.frameIdFor(laser_index_);
            dev_min_angle_ = -130.0;
            dev_max_angle_ = 130.0;
            dev_frequency_ = 0.0;
            has_beams_ = false;
        }

        void beginBeam() {
            beam_valid_ = true;
            beam_dist_ = 0.0;
            beam_rssi_ = 0.0;
        }

        void commitBeam() {
            const bool valid = beam_valid_ &&
                               beam_dist_ > node_.min_range_limit_ &&
                               beam_dist_ < node_.max_range_limit_;
            scan_.ranges.push_back(valid ? static_cast<float>(beam_dist_)
                                         : std::numeric_limits<float>::infinity());
            // 传递强度供检测器提取高亮反光贴
            scan_.intensities.push_back(static_cast<float>(beam_rssi_));
            has_beams_ = true;
        }

        void endLaser() {
            // 统一转换为 ROS 标准弧度 (rad)
            scan_.angle_min = dev_min_angle_ * M_PI / 180.0;
            scan_.angle_max = dev_max_angle_ * M_PI / 180.0;
            const size_t count = scan_.ranges.size();
            scan_.angle_increment = (count > 1)
                ? (scan_.angle_max - scan_.angle_min) /
                      static_cast<double>(count - 1)
                : 0.0;
            scan_.scan_time = (dev_frequency_ > 0.1)
                ? (1.0 / dev_frequency_) : 0.066;
            scan_.time_increment = (count > 0)
                ? scan_.scan_time / static_cast<double>(count) : 0.0;
            scan_.range_min = node_.min_range_limit_;
            scan_.range_max = node_.max_range_limit_;

            if (!has_beams_) {
                RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 3000,
                                     "雷达[%zu] beams 缺失或为空，本轮无有效数据",
                                     laser_index_);
            }
            // 即使本路无效也保留占位, 维持 JSON 数组索引与分通道话题编号一致。
            frame_->scans.push_back(std::move(scan_));
            frame_->valid.push_back(has_beams_ ? uint8_t{1} : uint8_t{0});
            ++laser_index_;
        }

        SeerLaserBridgeNode& node_;
        std::shared_ptr<LaserFrame> frame_;
        rclcpp::Time frame_stamp_;
        std::vector<Ctx> ctx_;
        std::string key_;
        bool saw_lasers_ = false;
        double ret_code_ = 0.0;
        size_t laser_index_ = 0;
        sensor_msgs::msg::LaserScan scan_;
        double dev_min_angle_ = -130.0;
        double dev_max_angle_ = 130.0;
        double dev_frequency_ = 0.0;
        bool has_beams_ = false;
        bool beam_valid_ = true;
        double beam_dist_ = 0.0;
        double beam_rssi_ = 0.0;
    };

    // 请求-响应一次; 返回 false 表示链路已不可信, 需要重连。
    bool receiveFrame() {
        sequence_++;
        request_packet_[2] = (sequence_ >> 8) & 0xFF;
        request_packet_[3] = sequence_ & 0xFF;
        if (!sendAll(sock_, request_packet_.data(), request_packet_.size())) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                 "请求发送失败 (API %d)", API_QUERY_LASER);
            return false;
        }

        // 整帧(头+体)共享一个 frame_timeout 预算, 避免慢速滴流翻倍占用。
        const auto deadline = std::chrono::steady_clock::now()
                              + std::chrono::milliseconds(frame_timeout_ms_);
        uint8_t header[HEADER_SIZE];
        if (!recvExact(sock_, header, HEADER_SIZE, deadline)) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                 "响应头部接收不完整/超时");
            return false;
        }

        if (header[0] != MAGIC) {
            return false; // 字节流可能错位, 丢弃连接下一帧重新同步
        }

        const uint32_t body_len = (static_cast<uint32_t>(header[4]) << 24) |
                                  (static_cast<uint32_t>(header[5]) << 16) |
                                  (static_cast<uint32_t>(header[6]) << 8) |
                                  (static_cast<uint32_t>(header[7]));
        const uint16_t resp_api = (static_cast<uint16_t>(header[8]) << 8) |
                                  header[9];

        if (resp_api != (API_QUERY_LASER + 10000) || body_len == 0 ||
            body_len > kMaxBodyLen) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                 "响应异常: api=%d (期望 %d), body_len=%u (上限 %u)",
                                 resp_api, API_QUERY_LASER + 10000, body_len,
                                 kMaxBodyLen);
            return false; // 响应体尚未读完, 必须断线避免下一帧读到残留数据
        }

        body_.resize(body_len);
        if (!recvExact(sock_, body_.data(), body_len, deadline)) {
            return false;
        }

        try {
            LaserSaxHandler handler(*this);
            if (!json::sax_parse(body_.begin(), body_.end(), &handler)) {
                return false; // 坏帧后重新同步, 避免长连接上的字节流错位
            }
            if (handler.retCode() != 0.0) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                     "控制器返回错误码: %d",
                                     static_cast<int>(handler.retCode()));
                return true;
            }
            if (!handler.sawLasers()) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                     "响应中缺少 lasers 数组或格式非法");
                return true;
            }
            auto frame = handler.takeFrame();
            if (frame->scans.empty()) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                     "响应 lasers 数组为空");
                return true;
            }
            storeFrame(std::move(frame));
            return true;
        } catch (const std::exception& e) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                  "JSON 点云解析异常: %s", e.what());
            return false; // 坏帧后重新同步, 避免长连接上的字节流错位
        }
    }

    // 专用 RX 线程: 建连/发送/接收/解析全部在这里完成, 与发布完全解耦。
    void rxLoop() {
        RCLCPP_INFO(this->get_logger(), "激光 RX 线程已启动");
        const auto period = std::chrono::duration<double>(1.0 / rate_hz_);
        while (running_.load()) {
            if (!ensureConnected()) {
                sleepFor(reconnect_delay_ms_);
                continue;
            }

            const auto started = std::chrono::steady_clock::now();
            if (!receiveFrame()) {
                disconnect();
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                     "激光数据链路中断, 准备重连");
                sleepFor(reconnect_delay_ms_);
                continue;
            }

            const auto elapsed = std::chrono::steady_clock::now() - started;
            if (elapsed < period) {
                const int remaining = static_cast<int>(
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        period - elapsed).count());
                if (remaining > 0) {
                    sleepFor(remaining);
                }
            }
        }
        RCLCPP_INFO(this->get_logger(), "激光 RX 线程已退出");
    }

    // ROS 定时器线程只负责发布最新帧, 不做任何网络阻塞操作。
    void publishLatest() {
        std::shared_ptr<const LaserFrame> frame;
        uint64_t seq = 0;
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            if (!latest_frame_ || latest_seq_ == published_seq_) {
                return;
            }
            frame = latest_frame_;
            seq = latest_seq_;
        }
        published_seq_ = seq;

        for (size_t idx = 0; idx < frame->scans.size(); ++idx) {
            if (!frame->valid[idx]) {
                continue;
            }
            const auto& scan = frame->scans[idx];

            // 发布为主 scan 话题
            if (static_cast<int>(idx) == target_idx_) {
                main_scan_pub_->publish(scan);
                RCLCPP_DEBUG(this->get_logger(),
                             "主通道 '%s' 已发布: %zu 点",
                             main_topic_.c_str(), scan.ranges.size());
            }

            // 分通道仅调试用: 开关关闭时连出口都不建, 省一份整帧序列化
            if (publish_per_laser_) {
                if (multi_scan_pubs_.size() <= idx) {
                    multi_scan_pubs_.resize(idx + 1);
                }
                if (!multi_scan_pubs_[idx]) {
                    multi_scan_pubs_[idx] =
                        this->create_publisher<sensor_msgs::msg::LaserScan>(
                            "scan_" + std::to_string(idx),
                            rclcpp::SensorDataQoS());
                }
                multi_scan_pubs_[idx]->publish(scan);
            }
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SeerLaserBridgeNode>());
    rclcpp::shutdown();
    return 0;
}
