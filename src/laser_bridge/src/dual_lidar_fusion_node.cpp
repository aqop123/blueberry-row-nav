#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <laser_geometry/laser_geometry.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using LaserScan = sensor_msgs::msg::LaserScan;
using PointCloud2 = sensor_msgs::msg::PointCloud2;
using SyncPolicy = message_filters::sync_policies::ApproximateTime<LaserScan, LaserScan>;

class DualLidarFusionNode : public rclcpp::Node {
public:
    DualLidarFusionNode() : Node("dual_lidar_fusion_node") {
        topic0_ = declare_parameter<std::string>("scan0_topic", "scan_0");
        topic1_ = declare_parameter<std::string>("scan1_topic", "scan_1");
        output_topic_ = declare_parameter<std::string>("output_topic", "/lidar/points_fused");
        target_frame_ = declare_parameter<std::string>("target_frame", "base_link");
        frame0_ = declare_parameter<std::string>("lidar0_frame", "laser_0_link");
        frame1_ = declare_parameter<std::string>("lidar1_frame", "laser_1_link");
        use_scan_frame_id_ = declare_parameter<bool>("use_scan_frame_id", false);
        queue_size_ = declare_parameter<int>("sync_queue_size", 10);
        max_sync_interval_ = declare_parameter<double>("max_sync_interval", 0.02);
        min_range_ = declare_parameter<double>("min_range", 0.05);
        max_range_ = declare_parameter<double>("max_range", 5.0);
        optional_range_filter_ = declare_parameter<bool>("enable_range_filter", true);
        max_points_ = declare_parameter<int>("max_points_per_cloud", 200000);
        publish_empty_ = declare_parameter<bool>("publish_empty_cloud", false);
        publish_raw_ = declare_parameter<bool>("publish_raw_clouds", false);
        publish_static_tf_ = declare_parameter<bool>("publish_static_tf", true);
        tf_timeout_ms_ = declare_parameter<int>("tf_timeout_ms", 50);
        stats_period_s_ = declare_parameter<double>("stats_period_s", 5.0);
        colorize_by_lidar_ = declare_parameter<bool>("colorize_by_lidar", true);
        lidar0_color_r_ = colorValue(declare_parameter<int>("lidar0_color_r", 0));
        lidar0_color_g_ = colorValue(declare_parameter<int>("lidar0_color_g", 255));
        lidar0_color_b_ = colorValue(declare_parameter<int>("lidar0_color_b", 255));
        lidar1_color_r_ = colorValue(declare_parameter<int>("lidar1_color_r", 255));
        lidar1_color_g_ = colorValue(declare_parameter<int>("lidar1_color_g", 0));
        lidar1_color_b_ = colorValue(declare_parameter<int>("lidar1_color_b", 255));

        sub0_.subscribe(this, topic0_, rmw_qos_profile_sensor_data);
        sub1_.subscribe(this, topic1_, rmw_qos_profile_sensor_data);
        sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
            SyncPolicy(static_cast<size_t>(std::max(1, queue_size_))), sub0_, sub1_);
        sync_->setMaxIntervalDuration(
            rclcpp::Duration::from_seconds(std::max(0.0, max_sync_interval_) + 1e-6));
        sync_->registerCallback(&DualLidarFusionNode::onSync, this);

        fused_pub_ = create_publisher<PointCloud2>(output_topic_, rclcpp::SensorDataQoS());
        if (publish_raw_) {
            cloud0_pub_ = create_publisher<PointCloud2>("/lidar/points_0", rclcpp::SensorDataQoS());
            cloud1_pub_ = create_publisher<PointCloud2>("/lidar/points_1", rclcpp::SensorDataQoS());
        }
        stats_pub_ = create_publisher<std_msgs::msg::String>("/lidar/fusion_stats", 10);

        if (publish_static_tf_) {
            static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
            publishConfiguredExtrinsics();
        }

        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        if (stats_period_s_ > 0.0) {
            stats_timer_ = create_wall_timer(
                std::chrono::duration<double>(stats_period_s_),
                std::bind(&DualLidarFusionNode::publishStats, this));
        }

        RCLCPP_INFO(get_logger(),
                    "双雷达融合启动: %s + %s -> %s @ %s, sync=%.3fs, range=[%.2f, %.2f], max_points=%d, source_color=%s",
                    topic0_.c_str(), topic1_.c_str(), output_topic_.c_str(),
                    target_frame_.c_str(), max_sync_interval_, min_range_, max_range_,
                    max_points_, colorize_by_lidar_ ? "ON" : "OFF");
    }

private:
    static uint8_t colorValue(int value) {
        return static_cast<uint8_t>(std::clamp(value, 0, 255));
    }

    struct Extrinsic {
        bool publish = false;
        std::string parent;
        std::string child;
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double roll = 0.0;
        double pitch = 0.0;
        double yaw = 0.0;
    };

    Extrinsic readExtrinsic(const std::string& prefix, const std::string& default_child) {
        Extrinsic e;
        e.publish = declare_parameter<bool>(prefix + ".publish_static_tf", false);
        e.parent = declare_parameter<std::string>(prefix + ".parent_frame", target_frame_);
        e.child = declare_parameter<std::string>(prefix + ".child_frame", default_child);
        e.x = declare_parameter<double>(prefix + ".translation.x", 0.0);
        e.y = declare_parameter<double>(prefix + ".translation.y", 0.0);
        e.z = declare_parameter<double>(prefix + ".translation.z", 0.0);
        e.roll = declare_parameter<double>(prefix + ".rotation.roll", 0.0);
        e.pitch = declare_parameter<double>(prefix + ".rotation.pitch", 0.0);
        e.yaw = declare_parameter<double>(prefix + ".rotation.yaw", 0.0);
        return e;
    }

    static geometry_msgs::msg::TransformStamped toTransform(const Extrinsic& e,
                                                            const rclcpp::Time& stamp) {
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = e.parent;
        t.child_frame_id = e.child;
        t.transform.translation.x = e.x;
        t.transform.translation.y = e.y;
        t.transform.translation.z = e.z;
        const double cy = std::cos(e.yaw * 0.5);
        const double sy = std::sin(e.yaw * 0.5);
        const double cp = std::cos(e.pitch * 0.5);
        const double sp = std::sin(e.pitch * 0.5);
        const double cr = std::cos(e.roll * 0.5);
        const double sr = std::sin(e.roll * 0.5);
        t.transform.rotation.w = cr * cp * cy + sr * sp * sy;
        t.transform.rotation.x = sr * cp * cy - cr * sp * sy;
        t.transform.rotation.y = cr * sp * cy + sr * cp * sy;
        t.transform.rotation.z = cr * cp * sy - sr * sp * cy;
        return t;
    }

    void publishConfiguredExtrinsics() {
        const auto stamp = now();
        std::vector<geometry_msgs::msg::TransformStamped> transforms;
        const auto e0 = readExtrinsic("extrinsics.lidar0", frame0_);
        const auto e1 = readExtrinsic("extrinsics.lidar1", frame1_);
        if (e0.publish) transforms.push_back(toTransform(e0, stamp));
        if (e1.publish) transforms.push_back(toTransform(e1, stamp));
        if (!transforms.empty()) {
            static_tf_broadcaster_->sendTransform(transforms);
            RCLCPP_INFO(get_logger(), "已发布 %zu 条静态雷达外参 TF", transforms.size());
        } else {
            RCLCPP_WARN(get_logger(),
                        "未启用静态外参 TF，请确认已有节点发布雷达到 %s 的变换",
                        target_frame_.c_str());
        }
    }

    bool isValidScan(const LaserScan& scan) const {
        if (scan.ranges.empty()) return false;
        if (!std::isfinite(scan.angle_min) || !std::isfinite(scan.angle_max) ||
            !std::isfinite(scan.angle_increment) || scan.angle_increment <= 0.0) {
            return false;
        }
        if (!std::isfinite(scan.range_min) || !std::isfinite(scan.range_max)) return false;
        const double lo = optional_range_filter_ ? min_range_ : scan.range_min;
        const double hi = optional_range_filter_ ? max_range_ : scan.range_max;
        return hi > lo && lo >= 0.0;
    }

    size_t countValidRanges(const LaserScan& scan) const {
        size_t count = 0;
        const double lo = optional_range_filter_ ? min_range_ : scan.range_min;
        const double hi = optional_range_filter_ ? max_range_ : scan.range_max;
        for (const float r : scan.ranges) {
            if (std::isfinite(r) && r >= lo && r <= hi) ++count;
        }
        return count;
    }

    // 只复制投影真正用到的字段, 跳过 intensities, 并复用 scratch 的 vector 容量。
    const LaserScan& filteredScan(const LaserScan& scan, LaserScan& scratch) const {
        if (!optional_range_filter_) return scan;
        scratch.header = scan.header;
        scratch.angle_min = scan.angle_min;
        scratch.angle_max = scan.angle_max;
        scratch.angle_increment = scan.angle_increment;
        scratch.time_increment = scan.time_increment;
        scratch.scan_time = scan.scan_time;
        scratch.range_min = scan.range_min;
        scratch.range_max = scan.range_max;
        scratch.ranges = scan.ranges;
        for (float& r : scratch.ranges) {
            if (!std::isfinite(r) || r < min_range_ || r > max_range_) {
                r = std::numeric_limits<float>::infinity();
            }
        }
        return scratch;
    }

    // 直接写入复用的输出消息, 避免每帧返回临时 PointCloud2。
    void projectScan(const LaserScan& scan, LaserScan& scratch, PointCloud2& out) {
        const LaserScan& usable = filteredScan(scan, scratch);
        projector_.projectLaser(usable, out, -1.0, laser_geometry::channel_option::Default);
    }

    // 直接从 PointCloud2 字段迭代写入复用缓冲, 跳过 PCL 中间点云与拷贝。
    // 返回 false 表示存在非有限点, 用于正确设置输出点云的 is_dense。
    static bool appendColored(pcl::PointCloud<pcl::PointXYZRGB>& dst, size_t offset,
                              const PointCloud2& src, size_t count,
                              uint8_t r, uint8_t g, uint8_t b) {
        bool finite = true;
        sensor_msgs::PointCloud2ConstIterator<float> x(src, "x");
        sensor_msgs::PointCloud2ConstIterator<float> y(src, "y");
        sensor_msgs::PointCloud2ConstIterator<float> z(src, "z");
        for (size_t i = 0; i < count; ++i, ++x, ++y, ++z) {
            pcl::PointXYZRGB& point = dst[offset + i];
            point.x = *x;
            point.y = *y;
            point.z = *z;
            point.r = r;
            point.g = g;
            point.b = b;
            point.a = 255;
            finite = finite && std::isfinite(point.x) && std::isfinite(point.y) &&
                     std::isfinite(point.z);
        }
        return finite;
    }

    bool transformToTarget(const PointCloud2& in, const std::string& frame,
                           const rclcpp::Time& stamp, PointCloud2& out) {
        if (frame.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "LaserScan frame_id 为空，无法查询 TF");
            ++transform_failures_;
            return false;
        }
        // 已在目标坐标系内, 无需查询 TF。
        if (frame == target_frame_) {
            out = in;
            out.header.stamp = stamp;
            out.header.frame_id = target_frame_;
            return true;
        }
        try {
            const int64_t timeout_ns = static_cast<int64_t>(std::max(0, tf_timeout_ms_)) * 1000000LL;
            const auto transform = tf_buffer_->lookupTransform(
                target_frame_, frame, stamp, rclcpp::Duration(0, timeout_ns));
            tf2::doTransform(in, out, transform);
            out.header.stamp = stamp;
            out.header.frame_id = target_frame_;
            return true;
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "TF %s -> %s 查询失败: %s",
                                 frame.c_str(), target_frame_.c_str(), ex.what());
            ++transform_failures_;
            return false;
        }
    }

    void onSync(const LaserScan::ConstSharedPtr& s0, const LaserScan::ConstSharedPtr& s1) {
        ++sync_success_;
        if (s0 && s1) {
            const rclcpp::Time stamp0(s0->header.stamp);
            const rclcpp::Time stamp1(s1->header.stamp);
            const double delta = std::abs((stamp0 - stamp1).seconds());
            accumulated_sync_delta_ += delta;
            max_sync_delta_ = std::max(max_sync_delta_, delta);
        }

        if (!s0 || !s1 || !isValidScan(*s0) || !isValidScan(*s1)) {
            ++invalid_scans_;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "同步到的 LaserScan 无效，丢弃本帧");
            return;
        }
        // 每帧每路只遍历一次 ranges, 结果同时用于空帧判断和无效点统计。
        const size_t valid0 = countValidRanges(*s0);
        const size_t valid1 = countValidRanges(*s1);
        if (valid0 == 0 || valid1 == 0) {
            ++invalid_scans_;
            return;
        }
        invalid_points_ += (s0->ranges.size() - valid0) +
                           (s1->ranges.size() - valid1);

        try {
            projectScan(*s0, scratch0_, cloud0_);
            projectScan(*s1, scratch1_, cloud1_);
        } catch (const std::exception& ex) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                                  "LaserScan 投影失败: %s", ex.what());
            ++invalid_scans_;
            return;
        }

        const std::string& frame0 = (!use_scan_frame_id_ || s0->header.frame_id.empty())
                                        ? frame0_ : s0->header.frame_id;
        const std::string& frame1 = (!use_scan_frame_id_ || s1->header.frame_id.empty())
                                        ? frame1_ : s1->header.frame_id;

        // 直接复用投影结果发布, 不再深拷贝整帧点云。
        if (publish_raw_) {
            cloud0_.header.frame_id = frame0;
            cloud1_.header.frame_id = frame1;
            cloud0_pub_->publish(cloud0_);
            cloud1_pub_->publish(cloud1_);
        }

        if (!transformToTarget(cloud0_, frame0, s0->header.stamp, base0_) ||
            !transformToTarget(cloud1_, frame1, s1->header.stamp, base1_)) {
            return;
        }

        const uint8_t white = 255;
        const uint8_t color0_r = colorize_by_lidar_ ? lidar0_color_r_ : white;
        const uint8_t color0_g = colorize_by_lidar_ ? lidar0_color_g_ : white;
        const uint8_t color0_b = colorize_by_lidar_ ? lidar0_color_b_ : white;
        const uint8_t color1_r = colorize_by_lidar_ ? lidar1_color_r_ : white;
        const uint8_t color1_g = colorize_by_lidar_ ? lidar1_color_g_ : white;
        const uint8_t color1_b = colorize_by_lidar_ ? lidar1_color_b_ : white;

        // max_points_per_cloud 同时作为最终融合点云的硬上限, 防止两路叠加后
        // 内存翻倍; 先转换第一路, 剩余配额再给第二路。
        const size_t cap = max_points_ > 0
                               ? static_cast<size_t>(max_points_)
                               : std::numeric_limits<size_t>::max();

        const size_t total0 = static_cast<size_t>(base0_.width) * base0_.height;
        const size_t total1 = static_cast<size_t>(base1_.width) * base1_.height;
        const size_t count0 = std::min(total0, cap);
        const size_t count1 = std::min(total1, cap - count0);

        try {
            fused_.clear();
            fused_.resize(count0 + count1);
            bool dense = appendColored(fused_, 0, base0_, count0,
                                       color0_r, color0_g, color0_b);
            dense = appendColored(fused_, count0, base1_, count1,
                                  color1_r, color1_g, color1_b) && dense;
            fused_.is_dense = dense;
        } catch (const std::exception& ex) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                                  "融合点转换失败: %s", ex.what());
            ++invalid_scans_;
            return;
        }
        if (fused_.empty() && !publish_empty_) return;

        // unique_ptr 发布避免 rclcpp 再复制一份整帧点云。
        auto output = std::make_unique<PointCloud2>();
        pcl::toROSMsg(fused_, *output);
        output->header.frame_id = target_frame_;
        output->header.stamp = s0->header.stamp;
        fused_pub_->publish(std::move(output));
        ++publish_success_;
        fused_point_count_ = fused_.size();
    }

    void publishStats() {
        std::ostringstream oss;
        const double avg = sync_success_ > 0 ? accumulated_sync_delta_ / sync_success_ : 0.0;
        oss << "sync_success=" << sync_success_
            << " sync_drop=" << invalid_scans_
            << " avg_sync_delta=" << avg
            << " max_sync_delta=" << max_sync_delta_
            << " transform_failure=" << transform_failures_
            << " invalid_point=" << invalid_points_
            << " publish_success=" << publish_success_
            << " fused_points=" << fused_point_count_;
        auto msg = std::make_unique<std_msgs::msg::String>();
        msg->data = oss.str();
        stats_pub_->publish(std::move(msg));
    }

    std::string topic0_;
    std::string topic1_;
    std::string output_topic_;
    std::string target_frame_;
    std::string frame0_;
    std::string frame1_;
    bool use_scan_frame_id_ = false;
    int queue_size_ = 10;
    double max_sync_interval_ = 0.02;
    double min_range_ = 0.05;
    double max_range_ = 5.0;
    bool optional_range_filter_ = true;
    int max_points_ = 200000;
    bool publish_empty_ = false;
    bool publish_raw_ = false;
    bool publish_static_tf_ = true;
    int tf_timeout_ms_ = 50;
    double stats_period_s_ = 5.0;
    bool colorize_by_lidar_ = true;
    uint8_t lidar0_color_r_ = 0;
    uint8_t lidar0_color_g_ = 255;
    uint8_t lidar0_color_b_ = 255;
    uint8_t lidar1_color_r_ = 255;
    uint8_t lidar1_color_g_ = 0;
    uint8_t lidar1_color_b_ = 255;

    message_filters::Subscriber<LaserScan> sub0_;
    message_filters::Subscriber<LaserScan> sub1_;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
    laser_geometry::LaserProjection projector_;

    // 回调内复用, 避免每帧重新分配投影/变换/合并缓冲区。
    LaserScan scratch0_;
    LaserScan scratch1_;
    PointCloud2 cloud0_;
    PointCloud2 cloud1_;
    PointCloud2 base0_;
    PointCloud2 base1_;
    pcl::PointCloud<pcl::PointXYZRGB> fused_;

    rclcpp::Publisher<PointCloud2>::SharedPtr fused_pub_;
    rclcpp::Publisher<PointCloud2>::SharedPtr cloud0_pub_;
    rclcpp::Publisher<PointCloud2>::SharedPtr cloud1_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_pub_;
    rclcpp::TimerBase::SharedPtr stats_timer_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

    size_t sync_success_ = 0;
    size_t invalid_scans_ = 0;
    size_t transform_failures_ = 0;
    size_t invalid_points_ = 0;
    size_t publish_success_ = 0;
    size_t fused_point_count_ = 0;
    double accumulated_sync_delta_ = 0.0;
    double max_sync_delta_ = 0.0;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DualLidarFusionNode>());
    rclcpp::shutdown();
    return 0;
}
