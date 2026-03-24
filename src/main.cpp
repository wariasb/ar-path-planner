// ---------------------------------------------------------------------------
// PathPlannerNode — ROS 2 node that computes an optimised reference path with
// a speed profile and performs collision avoidance with dynamic objects.
//
// Subscribed topics:
//   vehicle_state   (ar_interfaces/VehicleState)     — 60 Hz
//   dynamic_objects (ar_interfaces/DynamicObjects)    — 30 Hz
//
// Published topics:
//   reference_path  (ar_interfaces/ReferencePath)     — 20 Hz
//   reference_path_nav (nav_msgs/Path)                — 20 Hz  (backward compat)
// ---------------------------------------------------------------------------

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <ar_interfaces/msg/vehicle_state.hpp>
#include <ar_interfaces/msg/dynamic_objects.hpp>
#include <ar_interfaces/msg/reference_path.hpp>
#include <ar_interfaces/msg/path_point.hpp>

#include "types.hpp"
#include "config.hpp"
#include "nominal_path.hpp"
#include "path_optimizer.hpp"
#include "speed_profiler.hpp"
#include "collision_handler.hpp"

namespace {

class PathPlannerNode final : public rclcpp::Node {
public:
	PathPlannerNode()
		: rclcpp::Node("path_planner_node") {
		// ---- parameters ----
		config_file_ = declare_parameter<std::string>(
			"config_file", "config/config.ini");
		csv_file_ = declare_parameter<std::string>(
			"csv_file", "nominal_path/path.csv");
		frame_id_ = declare_parameter<std::string>("frame_id", "map");

		// ---- load config ----
		cfg_ = path_planner::ConfigLoader::load(config_file_);
		RCLCPP_INFO(get_logger(),
					"Config loaded: track_w=%.1f wheelbase=%.2f max_lat_acc=%.1f "
					"max_lon_acc=%.1f max_speed=%.1f min_speed=%.1f "
					"min_obj_dist=%.1f horizon=%d opt_iter=%d rate=%.1f Hz",
					cfg_.track_width, cfg_.vehicle.wheelbase,
					cfg_.dynamics.max_lat_acc, cfg_.dynamics.max_lon_acc,
					cfg_.dynamics.max_speed, cfg_.dynamics.min_speed,
					cfg_.min_object_distance,
					cfg_.planning_horizon_points,
					cfg_.optimization_iterations,
					cfg_.publish_rate_hz);

		// ---- load nominal path ----
		if (!nominal_.load(csv_file_)) {
			RCLCPP_ERROR(get_logger(),
						 "Failed to load nominal path from '%s'", csv_file_.c_str());
		} else {
			RCLCPP_INFO(get_logger(),
						"Nominal path loaded: %zu points, loop=%s",
						nominal_.points().size(),
						nominal_.is_loop() ? "yes" : "no");

			// ---- precompute optimised racing line ----
			precompute_optimized_path();
		}

		// ---- publishers ----
		ref_path_pub_ = create_publisher<ar_interfaces::msg::ReferencePath>(
			"reference_path_new", 10);
		nav_path_pub_ = create_publisher<nav_msgs::msg::Path>(
			"reference_path", 10);

		// ---- subscribers ----
		vehicle_sub_ = create_subscription<ar_interfaces::msg::VehicleState>(
			"vehicle_state", 10,
			std::bind(&PathPlannerNode::on_vehicle_state, this,
					  std::placeholders::_1));
		objects_sub_ = create_subscription<ar_interfaces::msg::DynamicObjects>(
			"dynamic_objects", 10,
			std::bind(&PathPlannerNode::on_dynamic_objects, this,
					  std::placeholders::_1));

		// ---- planning timer ----
		const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::duration<double>(1.0 / cfg_.publish_rate_hz));
		plan_timer_ = create_wall_timer(
			period, std::bind(&PathPlannerNode::planning_cycle, this));

		RCLCPP_INFO(get_logger(), "PathPlannerNode ready");

		// 30 Hz visualization timer
		vis_timer_ = create_wall_timer(
			std::chrono::milliseconds(33),
			std::bind(&PathPlannerNode::on_vis_timer, this));
	}

private:
	// -----------------------------------------------------------------
	// Visualization
	// -----------------------------------------------------------------

	static constexpr int kImageWidth = 800;
	static constexpr int kImageHeight = 600;

	cv::Point to_pixel(double x, double y, double cx, double cy) const {
		const int px = static_cast<int>((x - cx) + kImageWidth / 2.0);
		const int py = static_cast<int>((cy - y) + kImageHeight / 2.0);
		return {px, py};
	}

	void on_vis_timer() {
		if (optimized_path_.empty()) return;

		double cx, cy;
		size_t start_idx, end_idx;
		bool has_ego;
		std::vector<std::pair<double, double>> vis_objects;
		{
			std::lock_guard<std::mutex> lock(vis_mutex_);
			cx = vis_ego_x_;
			cy = vis_ego_y_;
			start_idx = vis_start_idx_;
			end_idx = vis_end_idx_;
			has_ego = vis_has_ego_;
			vis_objects = vis_objects_;
		}

		cv::Mat img(kImageHeight, kImageWidth, CV_8UC3, cv::Scalar(255, 255, 255));

		// Draw full optimized path as blue line (only visible segments)
		const double half_w = kImageWidth / 2.0;
		const double half_h = kImageHeight / 2.0;
		for (size_t i = 1; i < optimized_path_.size(); ++i) {
			const auto &p0 = optimized_path_[i - 1];
			const auto &p1 = optimized_path_[i];
			if ((p0.x < cx - half_w && p1.x < cx - half_w) ||
				(p0.x > cx + half_w && p1.x > cx + half_w) ||
				(p0.y < cy - half_h && p1.y < cy - half_h) ||
				(p0.y > cy + half_h && p1.y > cy + half_h)) {
				continue;
			}
			cv::line(img,
				to_pixel(p0.x, p0.y, cx, cy),
				to_pixel(p1.x, p1.y, cx, cy),
				cv::Scalar(255, 0, 0), 2, cv::LINE_AA);
		}

		// Draw published window as green dots and connecting lines
		for (size_t i = start_idx; i < end_idx && i < optimized_path_.size(); ++i) {
			const auto pt = to_pixel(optimized_path_[i].x, optimized_path_[i].y, cx, cy);
			cv::circle(img, pt, 3, cv::Scalar(0, 200, 0), cv::FILLED);
			if (i > start_idx) {
				cv::line(img,
					to_pixel(optimized_path_[i - 1].x, optimized_path_[i - 1].y, cx, cy),
					pt, cv::Scalar(0, 200, 0), 2, cv::LINE_AA);
			}
		}

		// Draw ego position as red dot (always at center)
		if (has_ego) {
			cv::circle(img, cv::Point(kImageWidth / 2, kImageHeight / 2), 5,
				cv::Scalar(0, 0, 255), cv::FILLED);
		}

		// Draw dynamic objects as orange dots
		for (const auto &obj : vis_objects) {
			cv::circle(img, to_pixel(obj.first, obj.second, cx, cy), 5,
				cv::Scalar(0, 165, 255), cv::FILLED);
		}

		cv::imshow("Path Planner Visualizer", img);
		cv::waitKey(1);
	}

	// -----------------------------------------------------------------
	// Startup: compute the full optimised path from the nominal line
	// -----------------------------------------------------------------

	void precompute_optimized_path() {
		optimized_path_ = nominal_.points();

		RCLCPP_INFO(get_logger(), "Optimising racing line (%d iterations) ...",
					cfg_.optimization_iterations);

		path_planner::PathOptimizer::optimize(
			optimized_path_,
			cfg_.track_width,
			cfg_.optimization_iterations,
			cfg_.optimization_weight,
			nominal_.is_loop());

		// Log curvature statistics
		double max_k = 0.0, sum_k2 = 0.0;
		for (const auto &p : optimized_path_) {
			const double ak = std::abs(p.curvature);
			if (ak > max_k) max_k = ak;
			sum_k2 += p.curvature * p.curvature;
		}
		RCLCPP_INFO(get_logger(),
					"Racing line ready: max_curvature=%.4f "
					"rms_curvature=%.4f total_length=%.1f m",
					max_k,
					std::sqrt(sum_k2 / optimized_path_.size()),
					optimized_path_.back().s);
	}

	// -----------------------------------------------------------------
	// Callbacks
	// -----------------------------------------------------------------

	void on_vehicle_state(
			const ar_interfaces::msg::VehicleState::SharedPtr msg) {
		ego_.x     = msg->pos.x;
		ego_.y     = msg->pos.y;
		ego_.vx    = msg->vel.x;
		ego_.vy    = msg->vel.y;
		ego_.ax    = msg->linear_acc.x;
		ego_.ay    = msg->linear_acc.y;
		ego_.roll  = msg->orient.x;
		ego_.pitch = msg->orient.y;
		ego_.yaw   = msg->orient.z;
		ego_.roll_rate  = msg->orient_vel.x;
		ego_.pitch_rate = msg->orient_vel.y;
		ego_.yaw_rate   = msg->orient_vel.z;
		have_ego_ = true;
	}

	void on_dynamic_objects(
			const ar_interfaces::msg::DynamicObjects::SharedPtr msg) {
		objects_.clear();
		objects_.reserve(msg->objects.size());
		for (const auto &o : msg->objects) {
			path_planner::DynamicObject obj;
			obj.id     = o.id;
			obj.x      = o.pos.x;
			obj.y      = o.pos.y;
			obj.vx     = o.vel.x;
			obj.vy     = o.vel.y;
			obj.roll   = o.orient.x;
			obj.pitch  = o.orient.y;
			obj.yaw    = o.orient.z;
			obj.size_x = o.size.x;
			obj.size_y = o.size.y;
			objects_.push_back(obj);
		}
	}

	// -----------------------------------------------------------------
	// Main planning cycle (runs at publish_rate_hz)
	// -----------------------------------------------------------------

	void planning_cycle() {
		if (!have_ego_ || optimized_path_.empty()) return;

		//print message
		printf("Planning cycle starting: ego=(%.2f, %.2f) speed=%.2f m/s objects=%zu\n",
			   ego_.x, ego_.y, ego_.speed(), objects_.size());

		// 1. Find closest point on the optimised path
		size_t closest = 0;
		{
			double best_d2 = std::numeric_limits<double>::max();
			for (size_t i = 0; i < optimized_path_.size(); ++i) {
				const double dx = optimized_path_[i].x - ego_.x;
				const double dy = optimized_path_[i].y - ego_.y;
				const double d2 = dx * dx + dy * dy;
				if (d2 < best_d2) {
					best_d2 = d2;
					closest = i;
				}
			}
		}

		// 2. Extract planning window (nominal & optimised)
		const size_t horizon = static_cast<size_t>(
			cfg_.planning_horizon_points);
		auto window = extract_window(optimized_path_, closest, horizon,
									 nominal_.is_loop());
		auto nominal_window = nominal_.extract_window(closest, horizon);

		// Update visualization state
		{
			std::lock_guard<std::mutex> lock(vis_mutex_);
			vis_ego_x_ = ego_.x;
			vis_ego_y_ = ego_.y;
			vis_start_idx_ = closest;
			vis_end_idx_ = nominal_.is_loop()
				? closest + std::min(horizon, optimized_path_.size())
				: std::min(closest + horizon, optimized_path_.size());
			vis_has_ego_ = true;

			vis_objects_.clear();
			const size_t obj_count = std::min(objects_.size(), static_cast<size_t>(5));
			for (size_t i = 0; i < obj_count; ++i) {
				vis_objects_.emplace_back(objects_[i].x, objects_[i].y);
			}
		}

		if (window.empty()) return;

		// 3. Compute speed profile
		path_planner::SpeedProfiler::compute(
			window, cfg_.dynamics, ego_.speed());

		// 4. Collision detection + avoidance
		path_planner::PathLevel level = path_planner::PathLevel::kOptimized;

		
		if (!objects_.empty()) {
			const auto collision = path_planner::CollisionHandler::detect(
				window, ego_, objects_, optimized_path_,
				nominal_.is_loop(), cfg_.min_object_distance);

			if (collision.detected) {
				const bool deviated =
					path_planner::CollisionHandler::generate_avoidance(
						window, collision, cfg_.track_width,
						cfg_.min_object_distance, nominal_window);

				// Recompute speed profile for the altered path
				path_planner::SpeedProfiler::compute(
					window, cfg_.dynamics, ego_.speed());

				level = path_planner::PathLevel::kAvoidance;

				RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
					"Collision avoidance: obj=%u ttc=%.2f s deviated=%s",
					collision.object_id, collision.time_to_collision,
					deviated ? "yes" : "no (speed reduction)");
			}
		}
		
		// 5. Publish ar_interfaces/ReferencePath
		publish_reference_path(window, level);

		// 6. Publish nav_msgs/Path (backward compatibility)
		publish_nav_path(window);

		RCLCPP_INFO(get_logger(),
					"Published reference path: %zu points, level=%s",
					window.size(),
					(level == path_planner::PathLevel::kOptimized) ? "optimized" :
					(level == path_planner::PathLevel::kAvoidance) ? "avoidance" : "nominal");

	}

	// -----------------------------------------------------------------
	// Helpers
	// -----------------------------------------------------------------

	static std::vector<path_planner::PathPoint> extract_window(
			const std::vector<path_planner::PathPoint> &path,
			size_t start, size_t count, bool is_loop) {
		const size_t n = path.size();
		count = std::min(count, n);
		std::vector<path_planner::PathPoint> w;
		w.reserve(count);
		for (size_t i = 0; i < count; ++i) {
			size_t idx = start + i;
			if (is_loop) {
				idx %= n;
			} else if (idx >= n) {
				break;
			}
			w.push_back(path[idx]);
		}
		// recompute relative arc-length
		if (!w.empty()) {
			w[0].s = 0.0;
			for (size_t i = 1; i < w.size(); ++i) {
				w[i].s = w[i - 1].s + w[i - 1].distance_to(w[i]);
			}
		}
		return w;
	}

	void publish_reference_path(
			const std::vector<path_planner::PathPoint> &window,
			path_planner::PathLevel level) {
		ar_interfaces::msg::ReferencePath msg;
		msg.header.stamp    = now();
		msg.header.frame_id = frame_id_;
		msg.path_level      = static_cast<uint8_t>(level);

		msg.points.reserve(window.size());
		for (const auto &p : window) {
			ar_interfaces::msg::PathPoint pp;
			pp.x         = p.x;
			pp.y         = p.y;
			pp.heading   = p.heading;
			pp.speed     = p.speed;
			pp.curvature = p.curvature;
			msg.points.push_back(pp);
		}
		ref_path_pub_->publish(msg);
	}

	void publish_nav_path(
			const std::vector<path_planner::PathPoint> &window) {
		nav_msgs::msg::Path msg;
		msg.header.stamp    = now();
		msg.header.frame_id = frame_id_;

		msg.poses.reserve(window.size());
		for (const auto &p : window) {
			geometry_msgs::msg::PoseStamped ps;
			ps.header = msg.header;
			ps.pose.position.x = p.x;
			ps.pose.position.y = p.y;
			ps.pose.position.z = 0.0;

			tf2::Quaternion q;
			q.setRPY(0.0, 0.0, p.heading);
			ps.pose.orientation = tf2::toMsg(q);

			msg.poses.push_back(std::move(ps));
		}
		nav_path_pub_->publish(msg);
	}

	// -----------------------------------------------------------------
	// Members
	// -----------------------------------------------------------------

	// Configuration
	std::string config_file_;
	std::string csv_file_;
	std::string frame_id_;
	path_planner::PlannerConfig cfg_;

	// Path data
	path_planner::NominalPath             nominal_;
	std::vector<path_planner::PathPoint>  optimized_path_;

	// Runtime state
	path_planner::VehicleState                ego_;
	bool                                      have_ego_ = false;
	std::vector<path_planner::DynamicObject>  objects_;

	// ROS2 handles
	rclcpp::Publisher<ar_interfaces::msg::ReferencePath>::SharedPtr ref_path_pub_;
	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr              nav_path_pub_;
	rclcpp::Subscription<ar_interfaces::msg::VehicleState>::SharedPtr  vehicle_sub_;
	rclcpp::Subscription<ar_interfaces::msg::DynamicObjects>::SharedPtr objects_sub_;
	rclcpp::TimerBase::SharedPtr plan_timer_;
	rclcpp::TimerBase::SharedPtr vis_timer_;

	// Visualization state (written by planning_cycle, read by vis timer)
	std::mutex vis_mutex_;
	double vis_ego_x_ = 0.0;
	double vis_ego_y_ = 0.0;
	size_t vis_start_idx_ = 0;
	size_t vis_end_idx_ = 0;
	bool vis_has_ego_ = false;
	std::vector<std::pair<double, double>> vis_objects_;
};

}  // namespace

int main(int argc, char **argv) {
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<PathPlannerNode>());
	rclcpp::shutdown();
	return 0;
}