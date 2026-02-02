#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <boost/asio.hpp>
#include <atomic>
#include <thread>
#include <vector>

class CamsenseX1Node : public rclcpp::Node
{
public:
  CamsenseX1Node();
  ~CamsenseX1Node();

private:
  bool printed_info_;
  bool speed_printed_;
  uint16_t speed_raw_;
  /* serial */
  boost::asio::io_context io_;
  boost::asio::serial_port serial_;

  /* ros */
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;

  /* thread */
  std::thread rx_thread_;
  std::atomic<bool> running_;

  /* data */
  std::vector<float> ranges_;
  std::vector<float> intensities_;

  /* buffer */
  uint8_t frame_[36];

  void serial_loop();
  bool read_frame();
  void parse_frame();
  void publish_scan();
};