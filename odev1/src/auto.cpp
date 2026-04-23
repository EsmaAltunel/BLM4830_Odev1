#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include <cmath>
#include <vector>
#include <algorithm>
#include <limits>

using namespace std::chrono_literals;

class PIDController
{
public:
    PIDController(double p, double i, double d, double mn, double mx)
        : kp(p), ki(i), kd(d), min_out(mn), max_out(mx) {}

    void reset()
    {
        integral = 0.0;
        prev_error = 0.0;
    }

    double compute(double error, double dt)
    {
        if (dt <= 0.0)
            return 0.0;
        integral = std::clamp(integral + error * dt, -10.0, 10.0);
        double out = kp * error + ki * integral + kd * (error - prev_error) / dt;
        prev_error = error;
        return std::clamp(out, min_out, max_out);
    }

private:
    double kp, ki, kd, min_out, max_out;
    double integral = 0.0, prev_error = 0.0;
};

class MAN1 : public rclcpp::Node
{
public:
    MAN1() : Node("Odev1"), 
        pid_(1.0, 0.0, 1.8, -1.2, 1.2),
        linear_pid_(7.0, 0.0, 2.5, 1.0, 20.0) 
    {
        cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/turtlebot4/diffdrive_controller/cmd_vel", 10);
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("/scan", 10, std::bind(&MAN1::scanCallback, this, std::placeholders::_1));

        last_time_ = this->now();
    }

private:
    
    double normalize_angle(double a)
    {
        while (a > 180.0)
            a -= 360.0;
        while (a < -180.0)
            a += 360.0;
        return a;
    }

    double getMinRange(const sensor_msgs::msg::LaserScan::SharedPtr &msg, double angle_rad)
    {
        double min_dist = msg->range_max; 
        bool found = false;

        double half = 10.0 * M_PI / 180.0;

        int s = std::max(0, (int)((angle_rad - half - msg->angle_min) / msg->angle_increment));
        int e = std::min((int)msg->ranges.size() - 1,
                         (int)((angle_rad + half - msg->angle_min) / msg->angle_increment));

        for (int i = s; i <= e; ++i)
        {
            double r = msg->ranges[i];

            if (std::isfinite(r) && r >= msg->range_min && r <= msg->range_max)
            {
                if (r < min_dist)
                {
                    min_dist = r;
                    found = true;
                }
            }
        }

        return found ? min_dist : msg->range_min;
    }


    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        auto current_time = this->now();
        double dt = (current_time - last_time_).seconds();
        last_time_ = current_time;
        if (dt <= 0.0) return;

        double dist_left = getMinRange(msg, 0.0);          
        double dist_front = getMinRange(msg, -M_PI / 2.0); 
        double dist_right = std::min(getMinRange(msg, M_PI), getMinRange(msg, -M_PI));

        geometry_msgs::msg::TwistStamped cmd;
        cmd.header.stamp = current_time;
        cmd.header.frame_id = "base_link";

        // ==========================================
        // DİNAMİK HIZ HESAPLAMASI (ÖN MESAFEYE GÖRE)
        // ==========================================
        // Önce varsayılan olarak PID'den hızı alıyoruz
        double target_linear = linear_pid_.compute(dist_front, dt); 
        double target_angular = 0.0;

        // --- 1. KÖŞE DURMA VE KAÇIŞ MANTIĞI (İLK KODDAN ALINAN 0.45/0.50 DEĞERLERİ) ---
        if (dist_front < 0.45 && abs(dist_left - dist_right) < 0.05) {
            target_linear = 0.0;
            target_angular = (dist_left > dist_right) ? 2.5 : -2.5; 
        }
        // --- 2. DAR ALAN KÖŞE MANEVRALARI ---
        else if (dist_front < 0.60 && dist_right < 0.60) { 

            target_linear = 0.0;
            target_angular = 2.5; 
        }
        else if (dist_front < 0.60 && dist_left < 0.60) {

            target_linear = 0.0;
            target_angular = -2.5; 
        }
        // --- 3. YAKIN MESAFE REFLEKSLERİ ---
        else if (dist_right < 0.20) { 
            target_linear = 0.0;
            target_angular = 1.2; 
        }
        else if (dist_left < 0.20) {
            target_linear = 0.0;
            target_angular = -1.2; 
        }
        // --- 4. YAKLAŞIM VE DÜZ YOL (PID) ---
        else if (dist_front < 0.8) {

            target_angular = (dist_left > dist_right) ? 1.6 : -1.6;
        }
        else {
            double error = dist_left - dist_right;
            target_angular = pid_.compute(error, dt);
        }

        cmd.twist.linear.x = target_linear;
        cmd.twist.angular.z = target_angular;
        cmd_pub_->publish(cmd);
    }

    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    
    PIDController pid_;
    PIDController linear_pid_; 
    rclcpp::Time last_time_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MAN1>());
    rclcpp::shutdown();
    return 0;
}