#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

class GhostFilterNode : public rclcpp::Node {
public:
    GhostFilterNode()
    : Node("ghost_filter"),
      tf_buffer_(get_clock()),
      tf_listener_(tf_buffer_)
    {
        declare_parameter<std::vector<std::string>>("peer_namespaces", std::vector<std::string>{});
        declare_parameter<double>("mask_radius", 0.3);

        peer_namespaces_ = get_parameter("peer_namespaces").as_string_array();
        mask_radius_     = get_parameter("mask_radius").as_double();

        sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { filter(msg); });

        pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
            "scan_filtered", rclcpp::SensorDataQoS());

        RCLCPP_INFO(get_logger(), "GhostFilter ready | peers=%zu mask_radius=%.2fm",
            peer_namespaces_.size(), mask_radius_);
    }

private:
    tf2_ros::Buffer           tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    std::vector<std::string>  peer_namespaces_;
    double                    mask_radius_;

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr    pub_;

    // 相手ロボットの位置を scan_frame で返す。
    //
    // 起動直後は map->odom (SLAM が最初のスキャンを処理してから配信) がまだなく、通常の
    // TF 検索は失敗する。ここで素通しすると、静止している相手ロボットが SLAM の最初の
    // 地図に壁として焼き付き、/map 上で相手の出発地点が障害物になって経路計画が失敗する。
    // SLAM 開始時の map->odom は恒等変換なので、その間だけ odom を map とみなして求める。
    // (全員の TF が揃うまでスキャンを捨てる方式は、SLAM が最初のスキャンを待って TF を
    //  出さないため互いに待ち合ってデッドロックする。)
    tf2::Vector3 lookup_peer(const std::string& scan_frame, const std::string& peer_ns)
    {
        const std::string peer_frame = peer_ns + "/base_footprint";
        if (tf_buffer_.canTransform(scan_frame, peer_frame, tf2::TimePointZero))
            return lookup(scan_frame, peer_frame).getOrigin();

        const std::string self_ns = scan_frame.substr(0, scan_frame.find('/'));
        const tf2::Transform self_scan =
            lookup("map", self_ns + "/map") * lookup(self_ns + "/odom", scan_frame);
        const tf2::Transform peer_base =
            lookup("map", peer_ns + "/map") * lookup(peer_ns + "/odom", peer_frame);
        return (self_scan.inverse() * peer_base).getOrigin();
    }

    tf2::Transform lookup(const std::string& target, const std::string& source)
    {
        tf2::Transform t;
        tf2::fromMsg(tf_buffer_.lookupTransform(target, source, tf2::TimePointZero).transform, t);
        return t;
    }

    void filter(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        auto out = *msg;
        const std::string& scan_frame = msg->header.frame_id;

        // 実機のLiDARドライバはno-return(検出なし)をinfで返す(REP-117)のが
        // 一般的だが、Gazebo classicのray sensorプラグインはrange_maxちょうど
        // の数値をそのまま返す。slam_toolboxはこのrange_maxちょうどの値を
        // 「確実にクリア」として扱わないため、センサー範囲内なのに永久に未知
        // のまま残るセルができる。ここでinfに正規化して costmap/slam_toolbox
        // 双方の既存レイトレーシングに正しく「range_maxまでクリア」と伝える。
        for (auto& r : out.ranges) {
            if (r >= out.range_max - 1e-3f) {
                // Gazebo returns range_max (not inf) for rays that hit nothing — normalize
                // to inf so slam_toolbox/costmap raytrace correctly as "clear to range_max".
                r = std::numeric_limits<float>::infinity();
            } else if (std::isfinite(r) && r > 0.0f && r < out.range_min) {
                // Gazebo may return the actual sub-range_min distance for objects in the
                // sensor blind zone (< range_min).  Clamp to range_min so cluster_detector
                // and Nav2 costmap treat the direction as "obstacle at closest measurable
                // distance" rather than silently discarding it.
                r = out.range_min;
            }
        }

        for (const auto& peer_ns : peer_namespaces_) {
            const std::string peer_frame = peer_ns + "/base_footprint";
            try {
                const auto peer = lookup_peer(scan_frame, peer_ns);
                const double ox = peer.x();
                const double oy = peer.y();

                for (size_t i = 0; i < out.ranges.size(); ++i) {
                    const float r = out.ranges[i];
                    if (!std::isfinite(r) || r <= 0.0f) continue;

                    const double angle = out.angle_min + i * out.angle_increment;
                    const double ex = r * std::cos(angle);
                    const double ey = r * std::sin(angle);

                    if (std::hypot(ex - ox, ey - oy) < mask_radius_)
                        out.ranges[i] = std::numeric_limits<float>::infinity();
                }
            } catch (const tf2::TransformException& e) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                    "TF lookup failed (%s): %s", peer_frame.c_str(), e.what());
            }
        }

        pub_->publish(out);
    }
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GhostFilterNode>());
    rclcpp::shutdown();
    return 0;
}
