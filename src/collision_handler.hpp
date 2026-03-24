#pragma once

#include "types.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace path_planner {

// ---------------------------------------------------------------------------
// Collision detection result
// ---------------------------------------------------------------------------

struct CollisionInfo {
	bool     detected          = false;
	size_t   path_index        = 0;      // index on the planning window
	uint32_t object_id         = 0;
	double   time_to_collision = 0.0;    // seconds
	double   obj_lateral_offset = 0.0;   // object offset from path (>0 = left)
};

// ---------------------------------------------------------------------------
// CollisionHandler — predicts collisions between the ego vehicle and
// dynamic objects, and generates avoidance paths when needed.
//
// Prediction model: each dynamic object is projected onto the optimised
// path (closest point), then advanced along the path at its current speed
// (as per the requirement that objects follow the optimised path).
// ---------------------------------------------------------------------------

class CollisionHandler {
public:
	// -----------------------------------------------------------------
	// Collision detection
	// -----------------------------------------------------------------

	/// Check for potential collisions between the ego trajectory (defined
	/// by the planning window and its speed profile) and a set of dynamic
	/// objects.  Returns the most imminent collision.
	static CollisionInfo detect(
			const std::vector<PathPoint> &window,
			const VehicleState & /*ego*/,
			const std::vector<DynamicObject> &objects,
			const std::vector<PathPoint> & /*full_optimized_path*/,
			bool /*path_is_loop*/,
			double min_distance) {
		if (window.empty() || objects.empty()) return {};

		CollisionInfo worst;
		worst.time_to_collision = std::numeric_limits<double>::max();

		// Pre-compute ego arrival time at each window point.
		// t[0] = 0, t[i] = t[i-1] + ds / v_avg
		std::vector<double> ego_time(window.size(), 0.0);
		for (size_t i = 1; i < window.size(); ++i) {
			const double ds = window[i - 1].distance_to(window[i]);
			const double v_avg = 0.5 * (window[i - 1].speed + window[i].speed);
			ego_time[i] = ego_time[i - 1] + ((v_avg > 0.1) ? ds / v_avg : 1e6);
		}

		for (const auto &obj : objects) {
			// Find the same reference on the planning window
			const size_t obj_win_idx = find_closest_on_path(
				obj.x, obj.y, window);

			// Object lateral offset from the path (signed, >0 = left)
			const double obj_lat = lateral_offset(
				obj.x, obj.y, window, obj_win_idx);

			// Object speed projected along the path.
			// Use dot product of object velocity with the path tangent.
			const double cos_h = std::cos(window[obj_win_idx].heading);
			const double sin_h = std::sin(window[obj_win_idx].heading);
			const double obj_s_speed = obj.vx * cos_h + obj.vy * sin_h;

			// Predict ego vs object arc-length over time and check for
			// overlap.  The ego starts at window index 0 (current pos).
			// The object starts at its projected window index.
			const double obj_s0 = window[obj_win_idx].s;

			for (size_t i = 0; i < window.size(); ++i) {
				const double t = ego_time[i];
				const double ego_s = window[i].s;
				const double obj_s = obj_s0 + obj_s_speed * t;
				const double gap = std::abs(ego_s - obj_s);

				// Also check lateral separation: combined half-widths
				const double lat_gap = std::abs(obj_lat);

				if (gap < min_distance && lat_gap < min_distance) {
					if (t < worst.time_to_collision) {
						worst.detected          = true;
						worst.path_index        = i;
						worst.object_id         = obj.id;
						worst.time_to_collision = t;
						worst.obj_lateral_offset = obj_lat;
					}
					break;  // first collision time for this object is enough
				}
			}
		}

		return worst;
	}

	// -----------------------------------------------------------------
	// Avoidance path generation
	// -----------------------------------------------------------------

	/// Modify `window` in-place to avoid the detected collision.
	/// Returns true if a feasible avoidance path was generated,
	/// false if the only option is to slow down (speed reduction).
	static bool generate_avoidance(
			std::vector<PathPoint> &window,
			const CollisionInfo &collision,
			double track_width,
			double min_distance,
			const std::vector<PathPoint> &nominal_window) {
		if (!collision.detected || window.size() < 5) return false;

		const double half_w = track_width / 2.0;
		const size_t n = window.size();
		const size_t col_idx = std::min(collision.path_index, n - 1);

		// Choose avoidance direction: deviate to the opposite side of the
		// object.
		const double direction = (collision.obj_lateral_offset >= 0.0)
								  ? -1.0   // object is left  → go right
								  :  1.0;  // object is right → go left

		// Desired lateral deviation magnitude
		const double deviation = direction * (min_distance + 1.0);

		// Define entry and exit zones around the collision point.
		// Use 20 % of the window on each side, minimum 10 points.
		const size_t zone_len = std::max(static_cast<size_t>(10),
										  n / 5);
		const size_t zone_start = (col_idx > zone_len) ? col_idx - zone_len : 0;
		const size_t zone_end   = std::min(col_idx + zone_len, n - 1);

		// Check feasibility: can we fit the deviation within track bounds?
		// Use the nominal positions as reference for lateral room.
		bool feasible = true;
		for (size_t i = zone_start; i <= zone_end; ++i) {
			// Current lateral offset from nominal
			const double dx = window[i].x - nominal_window[i].x;
			const double dy = window[i].y - nominal_window[i].y;
			const double current_lat = dx * nominal_window[i].nx
									  + dy * nominal_window[i].ny;
			const double blend = blend_factor(i, zone_start, col_idx, zone_end);
			const double proposed = current_lat + deviation * blend;
			if (std::abs(proposed) > half_w) {
				feasible = false;
				break;
			}
		}

		if (!feasible) {
			// Cannot deviate enough — fall back to speed reduction.
			// Reduce speed in the conflict zone to match or trail the object.
			apply_speed_reduction(window, collision, zone_start, zone_end);
			return false;
		}

		// Apply smooth lateral deviation using cosine blending
		for (size_t i = zone_start; i <= zone_end; ++i) {
			const double blend = blend_factor(i, zone_start, col_idx, zone_end);
			const double lat_shift = deviation * blend;
			window[i].x += lat_shift * nominal_window[i].nx;
			window[i].y += lat_shift * nominal_window[i].ny;
		}

		// Recompute geometry for the modified segment
		recompute_local_geometry(window);
		return true;
	}

private:
	/// Cosine blend factor: 0 at zone_start, 1 at col_idx, 0 at zone_end.
	static double blend_factor(size_t i, size_t start, size_t peak,
							   size_t end) {
		if (i <= start || i >= end) return 0.0;
		if (i <= peak) {
			const double t = static_cast<double>(i - start)
							/ static_cast<double>(peak - start);
			return 0.5 * (1.0 - std::cos(kPi * t));
		}
		const double t = static_cast<double>(i - peak)
						/ static_cast<double>(end - peak);
		return 0.5 * (1.0 + std::cos(kPi * t));
	}

	/// Find the index of the point on `path` closest to (x, y).
	static size_t find_closest_on_path(double x, double y,
									   const std::vector<PathPoint> &path) {
		size_t best = 0;
		double best_d2 = std::numeric_limits<double>::max();
		for (size_t i = 0; i < path.size(); ++i) {
			const double dx = path[i].x - x;
			const double dy = path[i].y - y;
			const double d2 = dx * dx + dy * dy;
			if (d2 < best_d2) {
				best_d2 = d2;
				best = i;
			}
		}
		return best;
	}

	/// Signed lateral offset of (x, y) from the path at index `idx`.
	/// Positive = left (normal direction).
	static double lateral_offset(double x, double y,
								 const std::vector<PathPoint> &path,
								 size_t idx) {
		const double dx = x - path[idx].x;
		const double dy = y - path[idx].y;
		return dx * path[idx].nx + dy * path[idx].ny;
	}

	/// Reduce speed in the conflict zone so the ego trails the object.
	static void apply_speed_reduction(std::vector<PathPoint> &window,
									  const CollisionInfo & /*col*/,
									  size_t zone_start,
									  size_t zone_end) {
		// Simple approach: halve speed in the conflict zone.
		// A more sophisticated version would match the object speed.
		for (size_t i = zone_start; i <= zone_end && i < window.size(); ++i) {
			window[i].speed *= 0.5;
			window[i].speed = std::max(window[i].speed, 1.0);
		}
	}

	/// Recompute heading, curvature and arc-length for the whole window.
	static void recompute_local_geometry(std::vector<PathPoint> &path) {
		const size_t n = path.size();
		if (n < 3) return;

		for (size_t i = 0; i < n; ++i) {
			const size_t prev = (i == 0) ? 0 : i - 1;
			const size_t next = (i == n - 1) ? n - 1 : i + 1;

			const double dx = path[next].x - path[prev].x;
			const double dy = path[next].y - path[prev].y;
			path[i].heading = std::atan2(dy, dx);
			path[i].nx = -std::sin(path[i].heading);
			path[i].ny =  std::cos(path[i].heading);
		}

		for (size_t i = 1; i + 1 < n; ++i) {
			const double ax = path[i - 1].x, ay = path[i - 1].y;
			const double bx = path[i].x,     by = path[i].y;
			const double cx = path[i + 1].x,  cy = path[i + 1].y;

			const double cross = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
			const double d_ab  = std::hypot(bx - ax, by - ay);
			const double d_bc  = std::hypot(cx - bx, cy - by);
			const double d_ac  = std::hypot(cx - ax, cy - ay);
			const double denom = d_ab * d_bc * d_ac;
			path[i].curvature = (denom > 1e-12) ? (2.0 * cross / denom) : 0.0;
		}
		path.front().curvature = (n > 1) ? path[1].curvature : 0.0;
		path.back().curvature  = (n > 1) ? path[n - 2].curvature : 0.0;

		path[0].s = 0.0;
		for (size_t i = 1; i < n; ++i) {
			path[i].s = path[i - 1].s + path[i - 1].distance_to(path[i]);
		}
	}
};

}  // namespace path_planner
