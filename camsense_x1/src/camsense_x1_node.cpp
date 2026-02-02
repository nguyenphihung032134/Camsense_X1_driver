#include "camsense_x1/camsense_x1_node.hpp"
#include <cmath>

using boost::asio::serial_port_base;

static constexpr int POINTS_PER_SCAN = 400;
static constexpr double ANGLE_OFFSET_DEG = -360;  // hiệu chỉnh góc nếu cần

CamsenseX1Node::CamsenseX1Node()
: Node("camsense_x1_node"),
  serial_(io_),
  running_(true),
  printed_info_(false),
  speed_printed_(false)
{
  scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/scan", 10);

  ranges_.assign(POINTS_PER_SCAN, 8.0f);
  intensities_.assign(POINTS_PER_SCAN, 0.0f);

  serial_.open("/dev/ttyUSB0");
  serial_.set_option(serial_port_base::baud_rate(115200));
  serial_.set_option(serial_port_base::character_size(8));
  serial_.set_option(serial_port_base::parity(serial_port_base::parity::none));
  serial_.set_option(serial_port_base::stop_bits(serial_port_base::stop_bits::one));

  rx_thread_ = std::thread(&CamsenseX1Node::serial_loop, this);

  RCLCPP_INFO(this->get_logger(), "==============================");
  RCLCPP_INFO(this->get_logger(), " Camsense X1 LiDAR Driver");
  RCLCPP_INFO(this->get_logger(), " Node name      : %s", this->get_name());
  RCLCPP_INFO(this->get_logger(), " Serial port    : /dev/ttyUSB0");
  RCLCPP_INFO(this->get_logger(), " Baudrate       : 115200");
  RCLCPP_INFO(this->get_logger(), " Scan points    : %d", POINTS_PER_SCAN);
  RCLCPP_INFO(this->get_logger(), " Angle range    : 0 ~ 360 deg");
  RCLCPP_INFO(this->get_logger(), " Frame ID       : laser");
  RCLCPP_INFO(this->get_logger(), " Topic          : /scan");
  RCLCPP_INFO(this->get_logger(), "==============================");
}

CamsenseX1Node::~CamsenseX1Node()
{
  running_ = false;
  if (rx_thread_.joinable())
    rx_thread_.join();
  serial_.close();
}

/* ================= SERIAL ================= */

void CamsenseX1Node::serial_loop()
{
  while (rclcpp::ok() && running_) {
    if (read_frame()) {
      parse_frame();
    }
  }
}

bool CamsenseX1Node::read_frame()
{
  uint8_t byte;

  while (running_) {
    boost::asio::read(serial_, boost::asio::buffer(&byte, 1));
    if (byte == 0x03) {
      boost::asio::read(serial_, boost::asio::buffer(&byte, 1));
      if (byte == 0x08) {
        frame_[0] = 0x03;
        frame_[1] = 0x08;
        boost::asio::read(serial_, boost::asio::buffer(frame_ + 2, 34));
        if (frame_[34] == 0x55 && frame_[35] == 0xAA)
          return true;
      }
    }
  }
  return false;
}

/* ================= PARSE ================= */
void CamsenseX1Node::parse_frame()
{
  /* ===== tốc độ quay ===== */
  if (!speed_printed_) {
    uint16_t speed_raw = (frame_[3] << 8) | frame_[2];
    double rps = speed_raw / 3840.0;
    RCLCPP_INFO(this->get_logger(),
      "Lidar speed: %.3f vòng/giây", rps);
    speed_printed_ = true;
  }

  /* ===== góc bắt đầu / kết thúc ===== */
  uint16_t start_raw = (frame_[5] << 8) | frame_[4];
  uint16_t end_raw   = (frame_[31] << 8) | frame_[30];

  double start_angle = start_raw / 64.0 - 640.0;
  double end_angle   = end_raw   / 64.0 - 640.0;

  double angle_res;
  if (end_angle < start_angle)
    angle_res = (end_angle + 360.0 - start_angle) / 8.0;
  else
    angle_res = (end_angle - start_angle) / 8.0;

  /* ===== xử lý 8 điểm ===== */
  for (int i = 0; i < 8; i++) {
    int base = 6 + i * 3;

    uint16_t dist = (frame_[base + 1] << 8) | frame_[base];
    uint8_t quality = frame_[base + 2];

    double measured_angle =
      start_angle + angle_res * i + ANGLE_OFFSET_DEG;

    /* chuẩn hóa về [0, 360) */
    while (measured_angle < 0) measured_angle += 360.0;
    while (measured_angle >= 360.0) measured_angle -= 360.0;

    /* map góc → index */
    int angle_index = static_cast<int>(
      std::round(measured_angle * POINTS_PER_SCAN / 360.0)
    );

    angle_index %= POINTS_PER_SCAN;
    if (angle_index < 0) angle_index += POINTS_PER_SCAN;

    /* ===== ĐẢO THEO TRỤC Y (GIỐNG DRIVER CHUẨN) ===== */
    angle_index = POINTS_PER_SCAN - 1 - angle_index;

    if (quality == 0) {
      ranges_[angle_index] = 8.0f;
      intensities_[angle_index] = 0.0f;
    } else {
      ranges_[angle_index] = dist * 0.001f;
      intensities_[angle_index] = quality;
    }
  }

  /* ===== kết thúc 1 vòng ===== */
  if (end_raw < start_raw) {
    publish_scan();
    std::fill(ranges_.begin(), ranges_.end(), 8.0f);
    std::fill(intensities_.begin(), intensities_.end(), 0.0f);
  }
}
/* ================= PUBLISH ================= */

void CamsenseX1Node::publish_scan()
{
  sensor_msgs::msg::LaserScan msg;
  msg.header.stamp = now();
  msg.header.frame_id = "laser";

  msg.angle_min = 0.0;
  msg.angle_max = 2.0 * M_PI;
  msg.angle_increment = 2.0 * M_PI / POINTS_PER_SCAN;

  msg.range_min = 0.05;
  msg.range_max = 8.0;

  msg.ranges = ranges_;
  msg.intensities = intensities_;

  scan_pub_->publish(msg);
}