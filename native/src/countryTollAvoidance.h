#ifndef OSMAND_COUNTRY_TOLL_AVOIDANCE_H
#define OSMAND_COUNTRY_TOLL_AVOIDANCE_H

#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>

// Same integer ray casting as OsmandRegions.contain / MapAlgorithms.ray_intersect_x.
// Polygons are closed x31/y31 pairs, copied once across JNI, never queried through Java.
struct CountryTollBoundary {
	std::vector<int32_t> coordinates;
	int32_t left, top, right, bottom;

	explicit CountryTollBoundary(std::vector<int32_t> points) : coordinates(std::move(points)) {
		left = right = coordinates[0];
		top = bottom = coordinates[1];
		for (size_t i = 2; i < coordinates.size(); i += 2) {
			left = std::min(left, coordinates[i]);
			right = std::max(right, coordinates[i]);
			top = std::min(top, coordinates[i + 1]);
			bottom = std::max(bottom, coordinates[i + 1]);
		}
	}

	bool contains(int32_t tx, int32_t ty) const {
		if (tx < left || tx > right || ty < top || ty > bottom) {
			return false;
		}
		int intersections = 0;
		for (size_t i = 2; i < coordinates.size(); i += 2) {
			int32_t prevX = coordinates[i - 2], prevY = coordinates[i - 1];
			int32_t x = coordinates[i], y = coordinates[i + 1], middleY = ty;
			if (prevY > y) {
				std::swap(x, prevX);
				std::swap(y, prevY);
			}
			if (y == middleY || prevY == middleY) {
				--middleY;
			}
			if (prevY > middleY || y < middleY) {
				continue;
			}
			int32_t intersection = y == prevY ? x : static_cast<int32_t>(
					x + (static_cast<double>(middleY) - y) * (static_cast<double>(x) - prevX) / (y - prevY));
			if (tx >= intersection) {
				++intersections;
			}
		}
		return intersections % 2 == 1;
	}
};

#endif