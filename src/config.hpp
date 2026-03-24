#pragma once

#include "types.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace path_planner {

// ---------------------------------------------------------------------------
// INI-file config loader (matches the style used in the controller module)
// ---------------------------------------------------------------------------

class ConfigLoader {
public:
	/// Load a PlannerConfig from an INI file.  Returns default values for
	/// any keys that are missing or unparseable.
	static PlannerConfig load(const std::string &path) {
		PlannerConfig cfg;
		std::ifstream file(path);
		if (!file.is_open()) {
			return cfg;
		}

		std::string section;
		std::string line;
		while (std::getline(file, line)) {
			// strip comments
			const auto cp = line.find_first_of("#;");
			if (cp != std::string::npos) line.resize(cp);
			line = trim(line);
			if (line.empty()) continue;

			// section header
			if (line.front() == '[' && line.back() == ']') {
				section = trim(line.substr(1, line.size() - 2));
				continue;
			}

			const auto eq = line.find('=');
			if (eq == std::string::npos) continue;
			const std::string key = trim(line.substr(0, eq));
			const std::string val = trim(line.substr(eq + 1));

			try {
				apply(cfg, section, key, val);
			} catch (...) {
				// silently skip unparseable values
			}
		}
		return cfg;
	}

private:
	static void apply(PlannerConfig &c, const std::string &s,
					  const std::string &k, const std::string &v) {
		const double d = std::stod(v);

		if (s == "track") {
			if (k == "width") c.track_width = d;
		} else if (s == "vehicle") {
			if      (k == "wheelbase")           c.vehicle.wheelbase          = d;
			else if (k == "max_steering_angle")  c.vehicle.max_steering_angle = d;
			else if (k == "mass")                c.vehicle.mass               = d;
			else if (k == "front_axle_distance") c.vehicle.lf                 = d;
			else if (k == "rear_axle_distance")  c.vehicle.lr                 = d;
		} else if (s == "dynamics") {
			if      (k == "max_lateral_acceleration")      c.dynamics.max_lat_acc  = d;
			else if (k == "max_longitudinal_acceleration") c.dynamics.max_lon_acc  = d;
			else if (k == "max_lateral_jerk")              c.dynamics.max_lat_jerk = d;
			else if (k == "max_longitudinal_jerk")         c.dynamics.max_lon_jerk = d;
			else if (k == "max_speed")                     c.dynamics.max_speed    = d;
			else if (k == "min_speed")                     c.dynamics.min_speed    = d;
		} else if (s == "safety") {
			if (k == "min_object_distance") c.min_object_distance = d;
		} else if (s == "planning") {
			if      (k == "horizon_points")          c.planning_horizon_points = static_cast<int>(d);
			else if (k == "optimization_iterations") c.optimization_iterations = static_cast<int>(d);
			else if (k == "optimization_weight")     c.optimization_weight     = d;
			else if (k == "publish_rate_hz")         c.publish_rate_hz         = d;
		}
	}

	static std::string trim(const std::string &s) {
		auto b = std::find_if_not(s.begin(), s.end(),
								  [](unsigned char c) { return std::isspace(c); });
		auto e = std::find_if_not(s.rbegin(), s.rend(),
								  [](unsigned char c) { return std::isspace(c); }).base();
		return (b >= e) ? std::string{} : std::string(b, e);
	}
};

}  // namespace path_planner
