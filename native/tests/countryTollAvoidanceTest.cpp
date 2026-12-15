#include "../src/countryTollAvoidance.h"

#include <cassert>
#include <iostream>
#include <limits>
#include <random>

int main() {
	CountryTollBoundary square({10, 10, 30, 10, 30, 30, 10, 30, 10, 10});
	assert(square.contains(20, 20));
	assert(!square.contains(9, 20));
	assert(!square.contains(31, 20));
	assert(!square.contains(20, 9));
	assert(!square.contains(20, 31));
	// Match Java's integer ray-casting convention exactly, including edge points.
	assert(square.contains(10, 20));
	assert(!square.contains(30, 20));
	assert(!square.contains(20, 10));
	assert(square.contains(20, 30));
	CountryTollBoundary reversed({10, 10, 10, 30, 30, 30, 30, 10, 10, 10});
	for (int y = 0; y <= 40; y++) {
		for (int x = 0; x <= 40; x++) {
			assert(square.contains(x, y) == reversed.contains(x, y));
		}
	}

	CountryTollBoundary concave({10, 10, 30, 10, 30, 20, 20, 20, 20, 30, 10, 30, 10, 10});
	assert(concave.contains(15, 25));
	assert(concave.contains(25, 15));
	assert(!concave.contains(25, 25));
	CountryTollBoundary degenerate({10, 10, 20, 10, 30, 10, 10, 10});
	assert(!degenerate.contains(20, 10));

	const int32_t max = std::numeric_limits<int32_t>::max();
	CountryTollBoundary large({max - 100, max - 100, max - 1, max - 100,
			max - 1, max - 1, max - 100, max - 1, max - 100, max - 100});
	assert(large.contains(max - 50, max - 50));
	assert(!large.contains(max, max - 50));
	CountryTollBoundary allCoordinates({0, 0, max, 0, max, max, 0, max, 0, 0});
	assert(allCoordinates.contains(max / 2, max / 2));
	assert(!allCoordinates.contains(max, max));

	// Deterministic property checks near both x31 limits; never depend on wall-clock seeds.
	std::mt19937 random(0x4f534d);
	for (int i = 0; i < 10000; i++) {
		int32_t left = random() % (max - 1000), top = random() % (max - 1000);
		int32_t right = left + 2 + random() % 998, bottom = top + 2 + random() % 998;
		CountryTollBoundary rectangle({left, top, right, top, right, bottom, left, bottom, left, top});
		assert(rectangle.contains(left + (right - left) / 2, top + (bottom - top) / 2));
		assert(!rectangle.contains(left - 1, top + 1));
		assert(!rectangle.contains(right + 1, top + 1));
		assert(!rectangle.contains(left + 1, top - 1));
		assert(!rectangle.contains(left + 1, bottom + 1));
	}

	// Optional x31/y31 boundary fixtures exported from the Java selector:
	// polygons, then point count/x-y pairs for each, then x/y/expected queries.
	int polygonCount;
	if (std::cin >> polygonCount) {
		std::vector<CountryTollBoundary> boundaries;
		for (int i = 0; i < polygonCount; i++) {
			int points;
			std::cin >> points;
			assert(points >= 3);
			std::vector<int32_t> coordinates(points * 2);
			for (auto& coordinate : coordinates) {
				std::cin >> coordinate;
			}
			boundaries.emplace_back(std::move(coordinates));
		}
		int queryCount;
		std::cin >> queryCount;
		for (int i = 0; i < queryCount; i++) {
			int32_t x, y;
			int expected;
			std::cin >> x >> y >> expected;
			bool actual = false;
			for (const auto& boundary : boundaries) {
				actual = actual || boundary.contains(x, y);
			}
			assert(actual == (expected != 0));
		}
		assert(std::cin.good());
		std::cout << "Country boundary Java/native parity: " << queryCount << " queries passed\n";
	}
	std::cout << "Native country toll boundary tests passed\n";
}