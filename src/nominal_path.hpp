#pragma once

#include "types.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace path_planner {

// ---------------------------------------------------------------------------
// NominalPath — loads the centre-line from a CSV file and computes derived
// geometric attributes (heading, curvature, arc-length, normals).
// ---------------------------------------------------------------------------

class NominalPath {
public:
	bool load(const std::string &csv_path) {
		std::ifstream file(csv_path);
		if (!file.is_open()) return false;

		points_.clear();
		std::string line;
		bool first_line = true;
		while (std::getline(file, line)) {
			line = strip(line);
			if (line.empty()) continue;

			// skip header row if the first field is non-numeric
			if (first_line) {
				first_line = false;
				if (!std::isdigit(static_cast<unsigned char>(line.front())) &&
					line.front() != '-' && line.front() != '+' && line.front() != '.') {
					continue;
				}
			}

			PathPoint pt{};
			if (parse_xy(line, pt.x, pt.y)) {
				points_.push_back(pt);
			}
		}

		if (points_.size() < 3) return false;

		detect_loop();
		compute_geometry();
		return true;
	}

	const std::vector<PathPoint> &points() const { return points_; }
	bool is_loop() const { return is_loop_; }

	/// Find the index of the path point closest to (x, y).
	size_t find_closest(double x, double y) const {
		size_t best = 0;
		double best_d2 = std::numeric_limits<double>::max();
		for (size_t i = 0; i < points_.size(); ++i) {
			const double dx = points_[i].x - x;
			const double dy = points_[i].y - y;
			const double d2 = dx * dx + dy * dy;
			if (d2 < best_d2) {
				best_d2 = d2;
				best = i;
			}
		}
		return best;
	}

	/// Extract a window of `count` points starting at `start_idx`,
	/// wrapping around if the path is a closed loop.
	std::vector<PathPoint> extract_window(size_t start_idx, size_t count) const {
		const size_t n = points_.size();
		count = std::min(count, n);
		std::vector<PathPoint> window;
		window.reserve(count);
		for (size_t i = 0; i < count; ++i) {
			size_t idx = start_idx + i;
			if (is_loop_) {
				idx %= n;
			} else if (idx >= n) {
				break;
			}
			window.push_back(points_[idx]);
		}
		// recompute arc-length relative to the window start
		if (!window.empty()) {
			window[0].s = 0.0;
			for (size_t i = 1; i < window.size(); ++i) {
				window[i].s = window[i - 1].s + window[i - 1].distance_to(window[i]);
			}
		}
		return window;
	}

private:
	bool parse_xy(const std::string &line, double &x, double &y) const {
		std::stringstream ss(line);
		std::string tok;
		std::vector<std::string> tokens;
		while (std::getline(ss, tok, ',')) tokens.push_back(tok);
		if (tokens.size() < 2) return false;
		try {
			x = std::stod(tokens[0]);
			y = std::stod(tokens[1]);
		} catch (...) {
			return false;
		}
		return true;
	}

	void detect_loop() {
		if (points_.size() < 10) {
			is_loop_ = false;
			return;
		}
		const double dx = points_.back().x - points_.front().x;
		const double dy = points_.back().y - points_.front().y;
		// threshold: 1 metre — generous for a 10 cm-spaced path
		is_loop_ = (dx * dx + dy * dy) < 1.0;
	}

	void compute_geometry() {
		const size_t n = points_.size();

		// ---- heading (tangent direction) ----
		for (size_t i = 0; i < n; ++i) {
			const size_t prev = (i == 0) ? (is_loop_ ? n - 1 : 0) : i - 1;
			const size_t next = (i == n - 1) ? (is_loop_ ? 0 : n - 1) : i + 1;

			const double dx = points_[next].x - points_[prev].x;
			const double dy = points_[next].y - points_[prev].y;
			points_[i].heading = std::atan2(dy, dx);

			// outward normal (perpendicular to heading, 90° left)
			points_[i].nx = -std::sin(points_[i].heading);
			points_[i].ny =  std::cos(points_[i].heading);
		}

		// ---- curvature (Menger curvature via three-point formula) ----
		for (size_t i = 0; i < n; ++i) {
			const size_t prev = (i == 0) ? (is_loop_ ? n - 1 : 0) : i - 1;
			const size_t next = (i == n - 1) ? (is_loop_ ? 0 : n - 1) : i + 1;
			if (prev == i || next == i) {
				points_[i].curvature = 0.0;
				continue;
			}

			const double ax = points_[prev].x, ay = points_[prev].y;
			const double bx = points_[i].x,    by = points_[i].y;
			const double cx = points_[next].x,  cy = points_[next].y;

			// 2D cross product = signed twice-area of triangle
			const double cross = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
			const double d_ab = std::hypot(bx - ax, by - ay);
			const double d_bc = std::hypot(cx - bx, cy - by);
			const double d_ac = std::hypot(cx - ax, cy - ay);
			const double denom = d_ab * d_bc * d_ac;
			points_[i].curvature = (denom > 1e-12) ? (2.0 * cross / denom) : 0.0;
		}

		// ---- cumulative arc length ----
		points_[0].s = 0.0;
		for (size_t i = 1; i < n; ++i) {
			points_[i].s = points_[i - 1].s + points_[i - 1].distance_to(points_[i]);
		}
	}

	static std::string strip(const std::string &s) {
		auto b = std::find_if_not(s.begin(), s.end(),
								  [](unsigned char c) { return std::isspace(c); });
		auto e = std::find_if_not(s.rbegin(), s.rend(),
								  [](unsigned char c) { return std::isspace(c); }).base();
		return (b >= e) ? std::string{} : std::string(b, e);
	}

	std::vector<PathPoint> points_;
	bool is_loop_ = false;
};

}  // namespace path_planner
