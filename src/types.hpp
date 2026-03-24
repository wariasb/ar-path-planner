#pragma once

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace path_planner {

constexpr double kPi = 3.14159265358979323846;

inline double normalize_angle(double angle) {
	while (angle > kPi) angle -= 2.0 * kPi;
	while (angle < -kPi) angle += 2.0 * kPi;
	return angle;
}

// ---------------------------------------------------------------------------
// Geometric primitives
// ---------------------------------------------------------------------------

struct Point2D {
	double x = 0.0;
	double y = 0.0;

	double distance_to(const Point2D &o) const {
		const double dx = o.x - x;
		const double dy = o.y - y;
		return std::sqrt(dx * dx + dy * dy);
	}

	double distance_sq_to(const Point2D &o) const {
		const double dx = o.x - x;
		const double dy = o.y - y;
		return dx * dx + dy * dy;
	}
};

// ---------------------------------------------------------------------------
// Path point — position + computed attributes
// ---------------------------------------------------------------------------

struct PathPoint {
	double x = 0.0;
	double y = 0.0;
	double heading   = 0.0;   // radians
	double curvature  = 0.0;
	double speed      = 0.0;   // m/s
	double s          = 0.0;   // cumulative arc length from path start

	// Outward unit normal (perpendicular to heading, pointing left)
	double nx = 0.0;
	double ny = 0.0;

	double distance_to(const PathPoint &o) const {
		const double dx = o.x - x;
		const double dy = o.y - y;
		return std::sqrt(dx * dx + dy * dy);
	}
};

// ---------------------------------------------------------------------------
// Vehicle state (local copy, matches ar_interfaces/VehicleState)
// ---------------------------------------------------------------------------

struct VehicleState {
	double x = 0.0, y = 0.0;
	double vx = 0.0, vy = 0.0;
	double ax = 0.0, ay = 0.0;
	double roll = 0.0, pitch = 0.0, yaw = 0.0;
	double roll_rate = 0.0, pitch_rate = 0.0, yaw_rate = 0.0;

	double speed() const { return std::sqrt(vx * vx + vy * vy); }
};

// ---------------------------------------------------------------------------
// Dynamic object (local copy, matches ar_interfaces/DynamicObject)
// ---------------------------------------------------------------------------

struct DynamicObject {
	uint32_t id = 0;
	double x = 0.0, y = 0.0;
	double vx = 0.0, vy = 0.0;
	double roll = 0.0, pitch = 0.0, yaw = 0.0;
	double size_x = 0.0, size_y = 0.0;

	double speed() const { return std::sqrt(vx * vx + vy * vy); }
};

// ---------------------------------------------------------------------------
// Configuration structs
// ---------------------------------------------------------------------------

struct BicycleModelParams {
	double wheelbase          = 2.4;
	double max_steering_angle = 0.6;
	double mass               = 1000.0;
	double lf                 = 1.2;   // CG to front axle
	double lr                 = 1.2;   // CG to rear axle
};

struct DynamicConstraints {
	double max_lat_acc  = 8.0;    // m/s²
	double max_lon_acc  = 10.0;   // m/s²
	double max_lat_jerk = 20.0;   // m/s³
	double max_lon_jerk = 30.0;   // m/s³
	double max_speed    = 80.0;   // m/s
	double min_speed    = 1.0;    // m/s
};

struct PlannerConfig {
	double              track_width = 10.0;
	BicycleModelParams  vehicle;
	DynamicConstraints  dynamics;
	double              min_object_distance     = 3.0;
	int                 planning_horizon_points = 200;
	int                 optimization_iterations = 100;
	double              optimization_weight     = 0.5;
	double              publish_rate_hz         = 20.0;
};

// ---------------------------------------------------------------------------
// Path level enumeration (mirrors ReferencePath.msg constants)
// ---------------------------------------------------------------------------

enum class PathLevel : uint8_t {
	kNominal   = 1,
	kOptimized = 2,
	kAvoidance = 3,
};

}  // namespace path_planner
