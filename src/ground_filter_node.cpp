#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <pcl/common/io.h>
#include <pcl/common/transforms.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <memory>
#include <string>

class GroundFilterNode : public rclcpp::Node
{
public:
  GroundFilterNode() : Node("ground_filter_node")
  {
    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/velodyne_points", 10,
      std::bind(&GroundFilterNode::callback, this, std::placeholders::_1));

    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/velodyne_filtered", 10);

    // Frame whose z axis is up, e.g. base_footprint. Empty: cut along the sensor's own z axis.
    // Read here only, so a later change is refused instead of accepted without effect.
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    level_frame_ = this->declare_parameter<std::string>("level_frame", "", startup_only);
    if (!level_frame_.empty()) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    }

    RCLCPP_INFO(this->get_logger(), "Ground filter node started");
  }

private:
  void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!readable(*msg)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Cloud dropped: x, y, z must be float32 and the data as long as the header says");
      return;
    }
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    pcl::PassThrough<pcl::PointXYZ> pass;
    // An empty cloud is not levelled: transformPointCloud divides by its width (PCL 1.12).
    pass.setInputCloud(
      level_frame_.empty() || cloud->empty() ? cloud : levelled(*cloud, msg->header));
    if (!pass.getInputCloud()) {return;}
    pass.setFilterFieldName("z");
    pass.setFilterLimits(-0.3, 5.0);

    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
    if (level_frame_.empty()) {
      pass.filter(*filtered);
    } else {  // choose on the levelled heights, publish the original points
      pcl::Indices kept;
      pass.filter(kept);
      pcl::copyPointCloud(*cloud, kept, *filtered);
    }

    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(*filtered, output);
    output.header = msg->header;
    pub_->publish(output);

    RCLCPP_INFO(this->get_logger(), "Input: %zu pts -> Filtered: %zu pts",
      cloud->size(), filtered->size());
  }

  // PCL copies what the header promises: it reads past the end of a short data array, and leaves
  // points at 0,0,0 (kept as obstacles) when x, y, z are not float32.
  static bool readable(const sensor_msgs::msg::PointCloud2 & msg)
  {
    int xyz = 0;
    for (const auto & f : msg.fields) {
      xyz += (f.name == "x" || f.name == "y" || f.name == "z") &&
        f.datatype == sensor_msgs::msg::PointField::FLOAT32 && f.offset + 4 <= msg.point_step;
    }
    const std::size_t row = std::size_t{msg.width} * msg.point_step;
    return xyz == 3 && msg.row_step >= row && msg.data.size() >= std::size_t{msg.row_step} * msg.height;
  }

  // The cloud turned (not moved) into level_frame, so z stays relative to the sensor and the limits
  // keep their meaning. Null when tf is missing: a tilted cut would pass floor off as obstacles.
  pcl::PointCloud<pcl::PointXYZ>::Ptr levelled(
    const pcl::PointCloud<pcl::PointXYZ> & cloud, const std_msgs::msg::Header & header)
  {
    try {
      const auto q = tf_buffer_->lookupTransform(
        level_frame_, header.frame_id, header.stamp,
        rclcpp::Duration::from_seconds(0.05)).transform.rotation;
      pcl::PointCloud<pcl::PointXYZ>::Ptr out(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::transformPointCloud(
        cloud, *out, Eigen::Affine3f(Eigen::Quaternionf(Eigen::Quaterniond(q.w, q.x, q.y, q.z))));
      return out;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000, "Cloud dropped, no tf: %s", e.what());
      return nullptr;
    }
  }

  std::string level_frame_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GroundFilterNode>());
  rclcpp::shutdown();
  return 0;
}
