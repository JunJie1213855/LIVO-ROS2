// Livox CustomMsg -> sensor_msgs/PointCloud2 converter for LVI-SAM (R3Live adaptation).
//
// Subscribes  : /livox/lidar  (livox_ros_driver2::msg::CustomMsg, reliable, depth 100)
// Publishes   : /points_raw   (sensor_msgs::msg::PointCloud2, fields x,y,z,intensity,ring,time)
//
// Semantics expected by imageProjection.cpp (verified against the ported source):
//   - a `ring` field is mandatory (node shuts down without it),
//   - `is_dense` must be true,
//   - a per-point float `time` field (timeField, default "time") holds the point
//     offset from the scan start in SECONDS (used for deskew).
//
// Livox CustomMsg/CustomPoint carry:
//   - msg->header.stamp: synchronized scan start (used for ROS timestamps),
//   - msg->timebase: device clock in HKU bags; not necessarily Unix epoch,
//   - pt.offset_time: uint32, per-point offset relative to timebase, in ns,
//   - pt.reflectivity: uint8, used as float intensity,
//   - pt.line: livox internal laser line (NOT a mechanical ring; ignored).
//
// Since Livox has no mechanical scan lines, `ring` is synthesized from the point
// elevation angle: elev = atan2(z, hypot(x,y)) mapped linearly over [-25 deg, +25 deg]
// into N_SCAN bins (clamped). This spreads points over the range-image rows that
// imageProjection builds (N_SCAN x Horizon_SCAN).
//
// Points that are NaN/inf or with range < 1.0 m or > 80 m are dropped (the < 1.0 m
// drop matches imageProjection's own range gate; the 80 m cap keeps the Livox
// clouds bounded).

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>

class LivoxConverter : public rclcpp::Node
{
public:
    LivoxConverter()
    : rclcpp::Node("lvi_sam_livox_converter")
    {
        n_scan_ = this->declare_parameter<int>("n_scan", 16);
        output_topic_ = this->declare_parameter<std::string>("output_topic", "/points_raw");
        input_topic_ = this->declare_parameter<std::string>("input_topic", "/livox/lidar");

        // reliable QoS, depth 100 (per R3Live adaptation spec)
        auto qos = rclcpp::QoS(rclcpp::KeepLast(100)).reliable();

        sub_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
            input_topic_, qos,
            std::bind(&LivoxConverter::cloudHandler, this, std::placeholders::_1));

        pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, qos);

        RCLCPP_INFO(this->get_logger(),
            "\033[1;32m----> Livox Converter Started (%s -> %s, N_SCAN=%d).\033[0m",
            input_topic_.c_str(), output_topic_.c_str(), n_scan_);
    }

private:
    void cloudHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
    {
        const uint32_t n = msg->point_num;

        // output layout: x(0) y(4) z(8) intensity(12) ring(16,uint16) time(20,float32), point_step 24
        sensor_msgs::msg::PointCloud2 out;
        // HKU bags retain a device-relative timebase; header.stamp is sensor-synchronized.
        out.header.stamp = msg->header.stamp;
        out.header.frame_id = msg->header.frame_id.empty() ? std::string("livox_frame")
                                                           : msg->header.frame_id;
        out.height = 1;
        out.width = 0;               // filled below
        out.is_bigendian = false;
        out.point_step = 24;
        out.is_dense = true;

        out.fields.resize(6);
        setField(out.fields[0], "x",         0, sensor_msgs::msg::PointField::FLOAT32, 1);
        setField(out.fields[1], "y",         4, sensor_msgs::msg::PointField::FLOAT32, 1);
        setField(out.fields[2], "z",         8, sensor_msgs::msg::PointField::FLOAT32, 1);
        setField(out.fields[3], "intensity",12, sensor_msgs::msg::PointField::FLOAT32, 1);
        setField(out.fields[4], "ring",     16, sensor_msgs::msg::PointField::UINT16, 1);
        setField(out.fields[5], "time",     20, sensor_msgs::msg::PointField::FLOAT32, 1);

        out.data.resize(static_cast<size_t>(n) * out.point_step);
        uint8_t * ptr = out.data.data();

        const double elev_min = -25.0 * M_PI / 180.0;
        const double elev_span = 50.0 * M_PI / 180.0;

        size_t kept = 0;
        for (uint32_t i = 0; i < n; ++i)
        {
            const auto & pt = msg->points[i];
            float x = pt.x, y = pt.y, z = pt.z;

            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
                continue;

            float range = std::sqrt(x * x + y * y + z * z);
            if (range < 1.0f || range > 80.0f)
                continue;

            // ring from elevation angle over [-25 deg, +25 deg], clamped
            double elev = std::atan2(static_cast<double>(z), std::hypot(static_cast<double>(x), static_cast<double>(y)));
            int bin = static_cast<int>(std::floor((elev - elev_min) / elev_span * n_scan_));
            if (bin < 0) bin = 0;
            if (bin > n_scan_ - 1) bin = n_scan_ - 1;
            uint16_t ring = static_cast<uint16_t>(bin);

            // per-point offset from scan start, in seconds (offset_time is ns)
            float time_sec = static_cast<float>(static_cast<double>(pt.offset_time) * 1e-9);

            float intensity = static_cast<float>(pt.reflectivity);

            std::memcpy(ptr + 0,  &x, 4);
            std::memcpy(ptr + 4,  &y, 4);
            std::memcpy(ptr + 8,  &z, 4);
            std::memcpy(ptr + 12, &intensity, 4);
            std::memcpy(ptr + 16, &ring, 2);
            std::memcpy(ptr + 20, &time_sec, 4);
            ptr += 24;
            ++kept;
        }

        out.width = static_cast<uint32_t>(kept);
        out.row_step = out.width * out.point_step;
        out.data.resize(static_cast<size_t>(out.width) * out.point_step);

        pub_->publish(out);
    }

    static void setField(sensor_msgs::msg::PointField & f, const std::string & name,
                         uint32_t offset, uint8_t datatype, uint32_t count)
    {
        f.name = name;
        f.offset = offset;
        f.datatype = datatype;
        f.count = count;
    }

    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;

    int n_scan_;
    std::string input_topic_;
    std::string output_topic_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LivoxConverter>());
    rclcpp::shutdown();
    return 0;
}
