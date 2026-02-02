#include <camsense_x1/camsense_x1.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <rclcpp/rclcpp.hpp>

#include <boost/asio.hpp>
#include <cmath>
#include <thread>
#include <atomic>
#include <algorithm>
#include <limits>

constexpr uint8_t SYNC1 = 0x55;
constexpr uint8_t SYNC2 = 0xAA;
constexpr uint8_t SYNC3 = 0x03;
constexpr uint8_t SYNC4 = 0x08;

constexpr int POINTS_PER_REV = 400;
constexpr double DEG2RAD = M_PI / 180.0;

CamsenseX1::CamsenseX1(
  const std::string & name,
  const rclcpp::NodeOptions & options)
: Node(name, options),
  io_(),
  serial_(io_),
  canceled_(false),
  state_(State::SYNC1)
{
  /* ---------- Parameters ---------- */
  declare_parameter<std::string>("port", "/dev/ttyUSB0");
  declare_parameter<int>("baudrate", 115200);
  declare_parameter<std::string>("frame_id", "laser");
  declare_parameter<double>("angle_offset", -11.0);

  get_parameter("port", port_);
  get_parameter("baudrate", baud_);
  get_parameter("frame_id", frame_id_);
  get_parameter("angle_offset", angle_offset_);

  /* ---------- Publisher ---------- */
  scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", 10);

  /* ---------- Init scan buffers ---------- */
  ranges_.resize(POINTS_PER_REV);
  intensities_.resize(POINTS_PER_REV);
  reset_scan();

  /* ---------- Serial ---------- */
  try {
    serial_.open(port_);
    serial_.set_option(boost::asio::serial_port_base::baud_rate(baud_));
    serial_.set_option(boost::asio::serial_port_base::character_size(8));
    serial_.set_option(boost::asio::serial_port_base::parity(
      boost::asio::serial_port_base::parity::none));
    serial_.set_option(boost::asio::serial_port_base::stop_bits(
      boost::asio::serial_port_base::stop_bits::one));
    serial_.set_option(boost::asio::serial_port_base::flow_control(
      boost::asio::serial_port_base::flow_control::none));
  } catch (...) {
    RCLCPP_FATAL(get_logger(), "Cannot open serial port %s", port_.c_str());
    rclcpp::shutdown();
  }

  RCLCPP_INFO(get_logger(), "Camsense X1 connected on %s", port_.c_str());
  RCLCPP_INFO(get_logger(), "========== Camsense X1 Info ==========");
  RCLCPP_INFO(get_logger(), "Port        : %s", port_.c_str());
  RCLCPP_INFO(get_logger(), "Baudrate    : %d", baud_);
  RCLCPP_INFO(get_logger(), "Frame ID    : %s", frame_id_.c_str());
  RCLCPP_INFO(get_logger(), "Angle offset: %.2f deg", angle_offset_);
  RCLCPP_INFO(get_logger(), "Resolution  : %d points/rev", POINTS_PER_REV);
  RCLCPP_INFO(get_logger(), "=====================================");

  /* ---------- Serial thread ---------- */
  serial_thread_ = std::thread([this]() {
    while (rclcpp::ok() && !canceled_) {
      parse_packet();
    }
  });

  /* ---------- Publish timer ---------- */
  publish_timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&CamsenseX1::publish_scan, this));
}

/* ================= Destructor ================= */
CamsenseX1::~CamsenseX1()
{
  canceled_ = true;
  if (serial_thread_.joinable()) serial_thread_.join();
  if (serial_.is_open()) serial_.close();
}

/* ================= Helpers ================= */
void CamsenseX1::serial_read(uint8_t * data, size_t len)
{
  boost::asio::read(serial_, boost::asio::buffer(data, len));
}

void CamsenseX1::reset_scan()
{
  std::fill(
    ranges_.begin(), ranges_.end(),
    std::numeric_limits<float>::infinity());
  std::fill(intensities_.begin(), intensities_.end(), 0.0f);
}

/* ================= Parser ================= */
void CamsenseX1::parse_packet()
{
  switch (state_) {

    case State::SYNC1:
      serial_read(buf_, 1);
      state_ = (buf_[0] == SYNC1) ? State::SYNC2 : State::SYNC1;
      break;

    case State::SYNC2:
      serial_read(buf_, 1);
      state_ = (buf_[0] == SYNC2) ? State::SYNC3 : State::SYNC1;
      break;

    case State::SYNC3:
      serial_read(buf_, 1);
      state_ = (buf_[0] == SYNC3) ? State::SYNC4 : State::SYNC1;
      break;

    case State::SYNC4:
      serial_read(buf_, 1);
      state_ = (buf_[0] == SYNC4) ? State::SPEED : State::SYNC1;
      break;

    case State::SPEED: {
  serial_read(buf_, 2);
  uint16_t raw_speed = buf_[1] << 8 | buf_[0];

  // Công thức phổ biến của Camsense / YDLIDAR
  // rpm = raw / 64.0
  motor_speed_rpm_ = raw_speed / 64.0;

  if (!speed_printed_ && motor_speed_rpm_ > 1.0) {
    double hz = motor_speed_rpm_ / 60.0;
    RCLCPP_INFO(
      get_logger(),
      "Lidar speed : %.2f RPM (%.2f Hz)",
      motor_speed_rpm_, hz
    );
    speed_printed_ = true;
  }

  state_ = State::START;
  break;
}

    case State::START: {
      serial_read(buf_, 2);
      uint16_t raw = buf_[1] << 8 | buf_[0];
      start_angle_ = raw / 64.0 - 640.0;
      state_ = State::DATA;
      break;
    }

    case State::DATA:
      serial_read(frame_, 24);   // 8 points
      state_ = State::END;
      break;

    case State::END: {
      serial_read(buf_, 2);
      uint16_t raw = buf_[1] << 8 | buf_[0];
      end_angle_ = raw / 64.0 - 640.0;
      state_ = State::CRC;
      break;
    }

    case State::CRC:
      serial_read(buf_, 2);  // skip CRC

      process_points();
      state_ = State::SYNC1;
      break;
  }
}

/* ================= Point processing ================= */
void CamsenseX1::process_points()
{
  double span = end_angle_ - start_angle_;
  if (span < 0) span += 360.0;
  double step = span / 8.0;

  for (int i = 0; i < 8; i++) {
    int j = i * 3;
    uint16_t raw_range = frame_[j + 1] << 8 | frame_[j];
    uint8_t intensity = frame_[j + 2];

    double angle = start_angle_ + step * i - angle_offset_;
    while (angle < 0) angle += 360.0;
    while (angle >= 360.0) angle -= 360.0;

    int idx = static_cast<int>(angle / 360.0 * POINTS_PER_REV);
    idx = std::clamp(idx, 0, POINTS_PER_REV - 1);
    /* ĐẢO SCAN Ở ĐÂY */
    idx = (POINTS_PER_REV - 1) - idx;

    if (raw_range == 0 || raw_range == 0x8000) {
      ranges_[idx] = std::numeric_limits<float>::infinity();
    } else {
      double r = raw_range / 1000.0;
      ranges_[idx] = std::clamp(r, 0.08, 8.0);
    }

    intensities_[idx] = intensity;
  }
}

/* ================= Publish ================= */
void CamsenseX1::publish_scan()
{
  sensor_msgs::msg::LaserScan scan;
  scan.header.stamp = now();
  scan.header.frame_id = frame_id_;

  scan.angle_min = 0.0;
  scan.angle_max = 2 * M_PI;
  scan.angle_increment = 2 * M_PI / POINTS_PER_REV;

  scan.scan_time = 0.1;
  scan.time_increment = scan.scan_time / POINTS_PER_REV;

  scan.range_min = 0.08;
  scan.range_max = 8.0;

  scan.ranges = ranges_;
  scan.intensities = intensities_;

  scan_pub_->publish(scan);
}