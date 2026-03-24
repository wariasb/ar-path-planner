#pragma once

#include "types.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace path_planner {

// ---------------------------------------------------------------------------
// PathOptimizer — computes the minimum-curvature racing line from a nominal
// centre-line path within the track-width bounds.
//
// Algorithm: iterative Laplacian smoothing with lateral clamping.
// Each interior point is pulled toward the midpoint of its neighbours
// (which reduces local curvature), then projected back onto the
// admissible lateral band defined by the track width.
// ---------------------------------------------------------------------------

class PathOptimizer {
public:
	/// Optimise the given path in-place.
	/// @param path         mutable path points (modified in-place)
	/// @param track_width  full track width in metres
	/// @param iterations   number of smoothing iterations
	/// @param alpha        smoothing weight in (0, 1]
	/// @param is_loop      whether the path is a closed circuit
	static void optimize(std::vector<PathPoint> &path,
						 double track_width,
						 int iterations,
						 double alpha,
						 bool is_loop) {
		const size_t n = path.size();
		if (n < 3) return;
		const double half_w = track_width / 2.0;

		// Store the original (nominal) positions and normals before smoothing
		// so that lateral offsets are always measured from the nominal line.
		struct Nominal { double x, y, nx, ny; };
		std::vector<Nominal> nominal(n);
		for (size_t i = 0; i < n; ++i) {
			nominal[i] = {path[i].x, path[i].y, path[i].nx, path[i].ny};
		}

		// Current lateral offsets from nominal (initialised to zero).
		std::vector<double> offsets(n, 0.0);

		for (int iter = 0; iter < iterations; ++iter) {
			// Determine loop range — if not a loop, skip the first and last
			// points so that the path endpoints stay on the nominal line.
			const size_t i_start = is_loop ? 0 : 1;
			const size_t i_end   = is_loop ? n : n - 1;

			for (size_t i = i_start; i < i_end; ++i) {
				const size_t prev = (i == 0) ? n - 1 : i - 1;
				const size_t next = (i == n - 1) ? 0 : i + 1;

				// Current positions including offsets
				const double x_prev = nominal[prev].x + offsets[prev] * nominal[prev].nx;
				const double y_prev = nominal[prev].y + offsets[prev] * nominal[prev].ny;
				const double x_curr = nominal[i].x    + offsets[i]    * nominal[i].nx;
				const double y_curr = nominal[i].y    + offsets[i]    * nominal[i].ny;
				const double x_next = nominal[next].x + offsets[next] * nominal[next].nx;
				const double y_next = nominal[next].y + offsets[next] * nominal[next].ny;

				// Midpoint of neighbours
				const double mid_x = 0.5 * (x_prev + x_next);
				const double mid_y = 0.5 * (y_prev + y_next);

				// Pull current point toward the midpoint
				const double target_x = x_curr + alpha * (mid_x - x_curr);
				const double target_y = y_curr + alpha * (mid_y - y_curr);

				// Project target back to lateral offset along the nominal normal
				const double dx = target_x - nominal[i].x;
				const double dy = target_y - nominal[i].y;
				double new_offset = dx * nominal[i].nx + dy * nominal[i].ny;

				// Clamp to track boundaries
				new_offset = std::clamp(new_offset, -half_w, half_w);
				offsets[i] = new_offset;
			}
		}

		// Apply optimised offsets to the path positions
		for (size_t i = 0; i < n; ++i) {
			path[i].x = nominal[i].x + offsets[i] * nominal[i].nx;
			path[i].y = nominal[i].y + offsets[i] * nominal[i].ny;
		}

		// Recompute geometry on the modified path
		recompute_geometry(path, is_loop);
	}

private:
	/// Recompute heading, curvature, normals and arc-length after positions
	/// have been modified.
	static void recompute_geometry(std::vector<PathPoint> &path, bool is_loop) {
		const size_t n = path.size();

		for (size_t i = 0; i < n; ++i) {
			const size_t prev = (i == 0) ? (is_loop ? n - 1 : 0) : i - 1;
			const size_t next = (i == n - 1) ? (is_loop ? 0 : n - 1) : i + 1;

			const double dx = path[next].x - path[prev].x;
			const double dy = path[next].y - path[prev].y;
			path[i].heading = std::atan2(dy, dx);

			path[i].nx = -std::sin(path[i].heading);
			path[i].ny =  std::cos(path[i].heading);
		}

		for (size_t i = 0; i < n; ++i) {
			const size_t prev = (i == 0) ? (is_loop ? n - 1 : 0) : i - 1;
			const size_t next = (i == n - 1) ? (is_loop ? 0 : n - 1) : i + 1;
			if (prev == i || next == i) {
				path[i].curvature = 0.0;
				continue;
			}

			const double ax = path[prev].x, ay = path[prev].y;
			const double bx = path[i].x,    by = path[i].y;
			const double cx = path[next].x,  cy = path[next].y;

			const double cross = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
			const double d_ab  = std::hypot(bx - ax, by - ay);
			const double d_bc  = std::hypot(cx - bx, cy - by);
			const double d_ac  = std::hypot(cx - ax, cy - ay);
			const double denom = d_ab * d_bc * d_ac;
			path[i].curvature = (denom > 1e-12) ? (2.0 * cross / denom) : 0.0;
		}

		path[0].s = 0.0;
		for (size_t i = 1; i < n; ++i) {
			path[i].s = path[i - 1].s + path[i - 1].distance_to(path[i]);
		}
	}
};

}  // namespace path_planner
