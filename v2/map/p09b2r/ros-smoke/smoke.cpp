#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <thread>
#include <iostream>
int main(int argc,char** argv) {
  using namespace std::chrono_literals;
  rclcpp::init(argc,argv);
  auto n=std::make_shared<rclcpp::Node>("p09b2r_abi_smoke");
  auto p=n->create_publisher<nav_msgs::msg::Odometry>("abi_odom",1);
  auto i=n->create_publisher<sensor_msgs::msg::Imu>("abi_imu",1);
  auto g=n->create_publisher<geometry_msgs::msg::PoseStamped>("abi_pose",1);
  auto s=n->create_publisher<std_msgs::msg::String>("abi_status",1);
  int calls=0;
  auto t=n->create_wall_timer(10ms,[&](){++calls;p->publish(nav_msgs::msg::Odometry{});i->publish(sensor_msgs::msg::Imu{});g->publish(geometry_msgs::msg::PoseStamped{});s->publish(std_msgs::msg::String{});});
  auto until=std::chrono::steady_clock::now()+2s;
  while(calls<2 && std::chrono::steady_clock::now()<until){rclcpp::spin_some(n);std::this_thread::sleep_for(5ms);}
  t->cancel();rclcpp::shutdown();
  if(calls<2)return 1;
  std::cout<<"P09B2R_ROS_ABI_SMOKE_PASS timer="<<calls<<std::endl;
  return 0;
}
