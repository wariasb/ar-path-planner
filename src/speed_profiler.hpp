#pragma once

#include "types.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace path_planner {

// ---------------------------------------------------------------------------
// SpeedProfiler — generates a feasible speed profile along a path that
// respects lateral/longitudinal acceleration and jerk constraints.
//
// Three-pass approach:
//   1. Curvature pass   — v_max from lateral acceleration limit
//   2. Forward pass      — limit speed increase by longitudinal acceleration
//   3. Backward pass     — limit speed decrease by longitudinal deceleration
//   4. Jerk smoothing    — limit rate of acceleration change
// ---------------------------------------------------------------------------

class SpeedProfiler {
public:
	/// Compute the speed at every point of `path` in-place.
	/// @param path          path points (speed field is written)
	/// @param dyn           dynamic constraints
	/// @param current_speed ego's current speed (used to seed the first point)
	static void compute(std::vector<PathPoint> &path,
						const DynamicConstraints &dyn,
						double current_speed) {
		if (path.empty()) return;
		const size_t n = path.size();

		// ------------------------------------------------------------------
		// Pass 1: curvature-based maximum speed
		// v <= sqrt(a_lat_max / |κ|)
		// ------------------------------------------------------------------
		for (auto &p : path) {
			const double abs_k = std::abs(p.curvature);
			if (abs_k > 1e-8) {
				p.speed = std::min(dyn.max_speed,
								   std::sqrt(dyn.max_lat_acc / abs_k));
			} else {
				p.speed = dyn.max_speed;
			}
			p.speed = std::clamp(p.speed, dyn.min_speed, dyn.max_speed);
		}

		// The first point is also limited by the vehicle's current speed
		// (we cannot instantaneously jump to a higher speed).
		path[0].speed = std::min(path[0].speed,
								 std::max(current_speed, dyn.min_speed));

		// ------------------------------------------------------------------
		// Pass 2: forward integration (acceleration limited)
		//   v[i+1]² <= v[i]² + 2·a_max·Δs
		// ------------------------------------------------------------------
		for (size_t i = 1; i < n; ++i) {
			const double ds = path[i - 1].distance_to(path[i]);
			const double v_fwd = std::sqrt(
				path[i - 1].speed * path[i - 1].speed
				+ 2.0 * dyn.max_lon_acc * ds);
			path[i].speed = std::min(path[i].speed, v_fwd);
		}

		// ------------------------------------------------------------------
		// Pass 3: backward integration (deceleration limited)
		//   v[i]² <= v[i+1]² + 2·a_max·Δs
		// ------------------------------------------------------------------
		for (size_t i = n - 1; i > 0; --i) {
			const double ds = path[i].distance_to(path[i - 1]);
			const double v_bwd = std::sqrt(
				path[i].speed * path[i].speed
				+ 2.0 * dyn.max_lon_acc * ds);
			path[i - 1].speed = std::min(path[i - 1].speed, v_bwd);
		}

		// ------------------------------------------------------------------
		// Pass 4: longitudinal jerk smoothing
		// Limit the rate of change of longitudinal acceleration.
		// ------------------------------------------------------------------
		smooth_jerk(path, dyn);

		// Ensure all speeds remain within global bounds
		for (auto &p : path) {
			p.speed = std::clamp(p.speed, dyn.min_speed, dyn.max_speed);
		}
	}

private:
	/// Forward pass that limits longitudinal jerk.
	static void smooth_jerk(std::vector<PathPoint> &path,
							const DynamicConstraints &dyn) {
		const size_t n = path.size();
		if (n < 3) return;

		// Compute longitudinal accelerations
		std::vector<double> accel(n, 0.0);
		for (size_t i = 1; i < n; ++i) {
			const double ds = path[i - 1].distance_to(path[i]);
			if (ds > 1e-9) {
				accel[i] = (path[i].speed * path[i].speed
							- path[i - 1].speed * path[i - 1].speed) / (2.0 * ds);
			}
		}

		// Forward jerk limit: |a[i] - a[i-1]| / dt  <=  max_lon_jerk
		for (size_t i = 2; i < n; ++i) {
			const double ds = path[i - 1].distance_to(path[i]);
			const double v_avg = 0.5 * (path[i - 1].speed + path[i].speed);
			if (v_avg < 1e-3) continue;
			const double dt = ds / v_avg;
			if (dt < 1e-9) continue;

			const double jerk = (accel[i] - accel[i - 1]) / dt;
			if (std::abs(jerk) > dyn.max_lon_jerk) {
				// Clamp jerk
				const double clamped_jerk = std::clamp(jerk,
					-dyn.max_lon_jerk, dyn.max_lon_jerk);
				const double new_acc = accel[i - 1] + clamped_jerk * dt;
				// Recompute speed: v² = v_prev² + 2·a·Δs
				const double v_sq = path[i - 1].speed * path[i - 1].speed
									+ 2.0 * new_acc * ds;
				if (v_sq > 0.0) {
					path[i].speed = std::min(path[i].speed, std::sqrt(v_sq));
				}
				// Update stored acceleration
				if (ds > 1e-9) {
					accel[i] = (path[i].speed * path[i].speed
								- path[i - 1].speed * path[i - 1].speed) / (2.0 * ds);
				}
			}
		}
	}
};

}  // namespace path_planner
