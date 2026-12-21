#ifndef _OSMAND_MVT_WRITE_H
#define _OSMAND_MVT_WRITE_H

#include <stdlib.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <string>

#include <SkPath.h>
#include "include/pathops/SkPathOps.h"
#include <vtzero/builder.hpp>
#include <vtzero/index.hpp>

#include "binaryRead.h"
#include "commonOsmAndCore.h"

typedef vtzero::key_index<std::unordered_map> KeyIdx;
typedef vtzero::value_index<vtzero::string_value_type, std::string, std::unordered_map> ValueIdx;
typedef vtzero::value_index<vtzero::sint_value_type, int32_t, std::unordered_map> IntValueIdx;

static constexpr int MAX_MVT_TILES_ZOOM = 15;
static constexpr int MVT_TILE_EXTENT_SHIFT = 12;
static constexpr int MVT_TILE_WIDTH = 1 << MVT_TILE_EXTENT_SHIFT; // 4096
static constexpr int MVT_TILE_PIXEL_SIZE = 512;
static constexpr int MVT_POLYGON_MIN_SIZE = 75; // polygonMinSizeToDisplay in default.render.xml
static constexpr int MVT_POLYGON_FILTER_MIN_ZOOM = 9;
static constexpr int MVT_POLYGON_FILTER_MAX_ZOOM = 14;

inline int scaleToTile(int coord, int tileStart, int shift) {
	int delta = coord - tileStart;
	if (shift == 0) {
		return delta;
	}
	if (shift < 0) {
		return delta * (1u << (-shift));
	}
	if (delta < 0)
	{
        auto uDelta = (1u << 31) + static_cast<unsigned int>(delta);
        return static_cast<int>((uDelta >> shift) + ((uDelta >> (shift - 1)) & 1) - (1u << (31 - shift)));
	}
	return (delta >> shift) + ((delta >> (shift - 1)) & 1);
}

inline bool scalePoint(std::pair<int, int>& point, const std::pair<int, int>& prevPoint,
                       const std::pair<int, int>& tileCorner, int shift) {
	point.first = scaleToTile(point.first, tileCorner.first, shift);
	point.second = scaleToTile(point.second, tileCorner.second, shift);
	if (point == prevPoint) {
		return false;
	}
	return true;
}

inline int computeOutCode(const std::pair<int, int>& p, const std::pair<int, int>& topLeft,
                          const std::pair<int, int>& bottomRight) {
	int result =
		(p.first < topLeft.first ? 1 : 0) | (p.first > bottomRight.first ? 2 : 0)
		| (p.second < topLeft.second ? 4 : 0) | (p.second > bottomRight.second ? 8 : 0);
	return result;
}

inline std::pair<int, int> getIntersectionX(const std::pair<int, int>& p0, const std::pair<int, int>& p1, int limit) {
	std::pair<int, int> result;
	int64_t dx = p1.first - p0.first;
	auto offset = dx / 2;
    auto num = static_cast<int64_t>(limit - p0.first) * (p1.second - p0.second);
	result.first = limit;
	result.second = p0.second + static_cast<int>((num + ((num ^ dx) < 0 ? -offset : offset)) / dx);
	return result;
}

inline std::pair<int, int> getIntersectionY(const std::pair<int, int>& p0, const std::pair<int, int>& p1, int limit) {
	std::pair<int, int> result;
	int64_t dy = p1.second - p0.second;
	auto offset = dy / 2;
    auto num = static_cast<int64_t>(limit - p0.second) * (p1.first - p0.first);
	result.first = p0.first + static_cast<int>((num + ((num ^ dy) < 0 ? -offset : offset)) / dy);
	result.second = limit;
	return result;
}

inline std::pair<int, int> getIntersection(int code, const std::pair<int, int>& p0, const std::pair<int, int>& p1,
                                           const std::pair<int, int>& topLeft, const std::pair<int, int>& bottomRight) {
	if ((code & 1) > 0) {
		return getIntersectionX(p0, p1, topLeft.first);
	}
	if ((code & 2) > 0) {
		return getIntersectionX(p0, p1, bottomRight.first);
	}
	if ((code & 4) > 0) {
		return getIntersectionY(p0, p1, topLeft.second);
	}
	return getIntersectionY(p0, p1, bottomRight.second);
}

inline void clipPolylineForTile(const coordinates& polyline, const std::pair<int, int>& topLeft,
	const std::pair<int, int>& bottomRight, const std::pair<int, int>& tileCorner, int shift,
	std::vector<coordinates>& result, std::pair<int, int>& center) {
	result.clear();
	if (polyline.size() < 2) {
		return;
	}
    coordinates segment;
	const auto size = polyline.size();
	segment.reserve(size);
    auto prevPoint = polyline[0];
	std::pair<int, int> sm(INT32_MIN, INT32_MIN);
	int prevCode = computeOutCode(prevPoint, topLeft, bottomRight);
	int64_t sumX = prevPoint.first;
	int64_t sumY = prevPoint.second;
	for (size_t i = 1; i < size; i++) {
        auto nextPoint = polyline[i];
		sumX += nextPoint.first;
		sumY += nextPoint.second;
    	int nextCode = computeOutCode(nextPoint, topLeft, bottomRight);
		auto p0 = prevPoint;
		auto p1 = nextPoint;
		int code0 = prevCode;
		int code1 = nextCode;
    	bool accept = false;
		while (true) {
			if ((code0 | code1) == 0) {
				accept = true;
				break;
			} else if ((code0 & code1) > 0) {
				break;
			} else if (code0 > 0) {
				p0 = getIntersection(code0, p0, p1, topLeft, bottomRight);
				code0 = computeOutCode(p0, topLeft, bottomRight);
			} else {
				p1 = getIntersection(code1, p0, p1, topLeft, bottomRight);
				code1 = computeOutCode(p1, topLeft, bottomRight);
			}
		}
		if (accept) {
			bool isEmpty = segment.empty();
			std::pair<int, int> m = p0;
			if (isEmpty) {
				sm = {INT32_MIN, INT32_MIN};
			}
			bool withPoint = scalePoint(m, sm, tileCorner, shift);
			if (isEmpty || segment.back() != m) {
				if (!isEmpty) {
			        result.push_back(std::move(segment));
					segment.clear();
				}
				if (withPoint) {
					segment.emplace_back(m);
					sm = m;
				}
			}
			m = p1;
			if (scalePoint(m, sm, tileCorner, shift)) {
				segment.emplace_back(m);
				sm = m;
			}
        } else if (!segment.empty()) {
	        result.push_back(std::move(segment));
			segment.clear();
        }
		prevPoint = nextPoint;
		prevCode = nextCode;
    }
    if (!segment.empty()) {
		result.push_back(std::move(segment));
    }
	center.first = static_cast<int>(sumX / size);
	center.second = static_cast<int>(sumY / size);
}

template<bool IsY, bool IsGreater>
inline bool isOutside(std::pair<int, int> p, int limit) {
    if (IsY) {
        return IsGreater ? (p.second > limit) : (p.second < limit);
    }
    return IsGreater ? (p.first > limit) : (p.first < limit);
}

template<bool IsY, bool IsGreater>
inline bool clipPolygonAgainstEdge(const coordinates& polygon,
	coordinates& result, int limit, std::pair<int, int> tileCorner, int shift, int64_t& sumX, int64_t& sumY) {
	auto sp = polygon.back();
	std::pair<int, int> sm(INT32_MIN, INT32_MIN);
	std::pair<int, int> m;
	bool sOutside = isOutside<IsY, IsGreater>(sp, limit);
    for (const auto p : polygon) {
		if (IsY && IsGreater)	{
			sumX += p.first;
			sumY += p.second;
		}
		bool pOutside = isOutside<IsY, IsGreater>(p, limit);
        if (!pOutside) {
            if (sOutside) {
				if (IsY) {
					m = getIntersectionY(sp, p, limit);
				} else {
					m = getIntersectionX(sp, p, limit);
				}
				if (!IsY && !IsGreater) {
					if (scalePoint(m, sm, tileCorner, shift)) {
						result.push_back(m);
						sm = m;
					}
				} else {
					result.push_back(m);
				}
			}
			if (!IsY && !IsGreater) {
				m = p;
				if (scalePoint(m, sm, tileCorner, shift)) {
					result.push_back(m);
					sm = m;
				}
			} else {
				result.push_back(p);
			}
        } else if (!sOutside) {
			if (IsY) {
				m = getIntersectionY(sp, p, limit);
			} else {
				m = getIntersectionX(sp, p, limit);
			}
			if (!IsY && !IsGreater) {
				if (scalePoint(m, sm, tileCorner, shift)) {
					result.push_back(m);
					sm = m;
				}
			} else {
				result.push_back(m);
			}
		}
        sp = p;
		sOutside = pOutside;
    }
	if (result.size() < 3) {
		return false;
	}
	return true;
}

inline void clipPolygonForTile(const coordinates& polygon, const std::pair<int, int>& topLeft,
	const std::pair<int, int>& bottomRight, const std::pair<int, int>& tileCorner, int shift,
	coordinates& temp, coordinates& result, std::pair<int, int>& center) {
	result.clear();
	const auto size = polygon.size();
	if (size < 3) {
		return;
	}
    result.reserve(size + 4);
	temp.clear();
	temp.reserve(size + 4);
	int64_t sumX = 0;
	int64_t sumY = 0;
	if (!clipPolygonAgainstEdge<true, true>(polygon, temp, bottomRight.second, tileCorner, shift, sumX, sumY)) {
		return;
	}
	if (!clipPolygonAgainstEdge<false, true>(temp, result, bottomRight.first, tileCorner, shift, sumX, sumY)) {
		result.clear();
		return;
	}
	temp.clear();
	if (!clipPolygonAgainstEdge<true, false>(result, temp, topLeft.second, tileCorner, shift, sumX, sumY)) {
		result.clear();
		return;
	}
	result.clear();
	if (!clipPolygonAgainstEdge<false, false>(temp, result, topLeft.first, tileCorner, shift, sumX, sumY)) {
		result.clear();
		return;
	}
	center.first = static_cast<int>(sumX / size);
	center.second = static_cast<int>(sumY / size);
}

inline int64_t mvtSignedRingArea2(const coordinates& ring) {
	int64_t area = 0;
	auto prevPoint = ring.back();
	for (const auto& p : ring) {
		area += static_cast<int64_t>(prevPoint.first) * p.second
			- static_cast<int64_t>(p.first) * prevPoint.second;
		prevPoint = p;
	}
	return area;
}

inline void mvtAddPathRing(SkPath& path, const coordinates& ring) {
	path.moveTo(ring.front().first, ring.front().second);
	for (size_t i = 1; i < ring.size(); i++) {
		path.lineTo(ring[i].first, ring[i].second);
	}
	path.close();
}

// Split contours that touch themselves at a vertex into individual rings.
inline bool mvtSplitRing(coordinates& ring, std::vector<coordinates>& result) {
	if (ring.size() < 3) {
		return false;
	}
	size_t size = ring.size();
	if (ring.front() == ring.back()) {
		size--;
	}
	std::map<int_pair, size_t> positions;
	size_t end = 0;
	bool split = false;
	for (size_t i = 0; i < size; i++) {
		const auto& point = ring[i];
		auto inserted = positions.emplace(point, end);
		if (inserted.second) {
			if (end != i) {
				ring[end] = point;
			}
			end++;
			continue;
		}
		const size_t start = inserted.first->second;
		if (end - start >= 3) {
			coordinates loop(ring.begin() + start, ring.begin() + end);
			if (mvtSignedRingArea2(loop) != 0) {
				result.push_back(std::move(loop));
			}
		}
		for (size_t j = start + 1; j < end; j++) {
			positions.erase(ring[j]);
		}
		end = start + 1;
		split = true;
	}
	ring.resize(end);
	if (ring.size() >= 3 && mvtSignedRingArea2(ring) != 0) {
		result.push_back(std::move(ring));
	}
	return split;
}

inline bool mvtSimplifyRings(SkPath& path, std::vector<coordinates>& rings) {
	// Repeat on the integer grid when intersections introduced fractional vertices
	// or touching contours. Simplification alone may leave self-tangencies.
	for (int pass = 0; pass < 2; pass++) {
		SkPath simplified;
		if (!Simplify(path, &simplified)) {
			return pass > 0;
		}
		std::vector<coordinates> result;
		coordinates ring;
		bool changed = false;
		SkPath::Iter iter(simplified, true);
		SkPoint points[4];
		for (auto verb = iter.next(points); verb != SkPath::kDone_Verb; verb = iter.next(points)) {
			if (verb == SkPath::kClose_Verb) {
				if (mvtSplitRing(ring, result)) {
					changed = true;
				}
				ring.clear();
				continue;
			}
			if (verb != SkPath::kMove_Verb && verb != SkPath::kLine_Verb) {
				return pass > 0;
			}
			const auto& p = points[verb == SkPath::kMove_Verb ? 0 : 1];
			const int_pair point(std::lround(p.x()), std::lround(p.y()));
			if (point.first != p.x() || point.second != p.y()) {
				changed = true;
			}
			ring.push_back(point);
		}
		rings.swap(result);
		if (!changed || rings.empty() || pass == 1) {
			break;
		}
		path.reset();
		path.setFillType(SkPathFillType::kEvenOdd);
		for (const auto& r : rings) {
			mvtAddPathRing(path, r);
		}
	}
	return true;
}

// A scanline between integer vertex heights gives a point strictly inside a ring.
inline std::pair<double, double> mvtRingInteriorPoint(const coordinates& ring, const SkRect& bounds) {
	std::vector<double> crossings;
	for (double y = bounds.top() + 0.5; y < bounds.bottom(); y += 1.0) {
		crossings.clear();
		auto prev = ring.back();
		for (const auto& p : ring) {
			if ((prev.second > y) != (p.second > y)) {
				crossings.push_back(prev.first + (y - prev.second) * (p.first - prev.first) / (p.second - prev.second));
			}
			prev = p;
		}
		std::sort(crossings.begin(), crossings.end());
		for (size_t i = 1; i < crossings.size(); i += 2) {
			if (crossings[i - 1] < crossings[i]) {
				return {(crossings[i - 1] + crossings[i]) * 0.5, y};
			}
		}
	}
	return {ring.front().first, ring.front().second};
}

inline bool mvtRingContainsPoint(const coordinates& ring, const std::pair<double, double>& point) {
	int winding = 0;
	auto prev = ring.back();
	const double y = point.second;
	for (const auto& p : ring) {
		if ((prev.second > y) != (p.second > y)) {
			const double x = prev.first + (y - prev.second) * (p.first - prev.first) / (p.second - prev.second);
			// Allow for rounding in the intersection calculation (MVT coordinate units).
			if (std::abs(point.first - x) <= 1e-9) {
				return true;
			}
			if (point.first < x) {
				winding += p.second > prev.second ? 1 : -1;
			}
		}
		prev = p;
	}
	return winding != 0;
}

inline void mvtNormalizePolygon(std::vector<coordinates>& rings, bool evenOdd) {
	SkPath path;
	path.setFillType(evenOdd ? SkPathFillType::kEvenOdd : SkPathFillType::kWinding);
	for (size_t i = 0; i < rings.size(); i++) {
		auto& ring = rings[i];
		// Keep the original OBF ring roles if Skia cannot simplify the path.
		if ((mvtSignedRingArea2(ring) > 0) != (i == 0)) {
			std::reverse(ring.begin(), ring.end());
		}
		mvtAddPathRing(path, ring);
	}
	if (!mvtSimplifyRings(path, rings)) {
		const int64_t outerArea2 = mvtSignedRingArea2(rings.front());
		if (outerArea2 == 0) {
			rings.clear();
		} else {
			rings.erase(std::remove_if(rings.begin() + 1, rings.end(), [](const coordinates& ring) {
				return mvtSignedRingArea2(ring) == 0;
			}), rings.end());
		}
		return;
	}
	if (rings.size() <= 1) {
		if (!rings.empty() && mvtSignedRingArea2(rings.front()) < 0) {
			std::reverse(rings.front().begin(), rings.front().end());
		}
		return;
	}

	// Find each ring's nearest enclosing ring, then emit each exterior followed by its holes.
	struct RingInfo {
		size_t index;
		int64_t area;
		SkRect bounds;
		int outer;
		int nextHole;
		int lastHole;
	};
	std::vector<RingInfo> order;
	order.reserve(rings.size());
	SkRect totalBounds = SkRect::MakeEmpty();
	for (size_t i = 0; i < rings.size(); i++) {
		const auto& ring = rings[i];
		SkRect bounds = SkRect::MakeLTRB(ring.front().first, ring.front().second,
		                                 ring.front().first, ring.front().second);
		for (const auto& p : ring) {
			bounds.fLeft = std::min(bounds.fLeft, static_cast<float>(p.first));
			bounds.fTop = std::min(bounds.fTop, static_cast<float>(p.second));
			bounds.fRight = std::max(bounds.fRight, static_cast<float>(p.first));
			bounds.fBottom = std::max(bounds.fBottom, static_cast<float>(p.second));
		}
		totalBounds.join(bounds);
		order.push_back({i, mvtSignedRingArea2(ring), bounds, -1, -1, -1});
	}
	std::sort(order.begin(), order.end(), [](const RingInfo& a, const RingInfo& b) {
		return std::abs(a.area) > std::abs(b.area);
	});
	quad_tree<int> parents(totalBounds);
	std::vector<int> candidates;
	const int ringCount = static_cast<int>(order.size());
	for (int i = 0; i < ringCount; i++) {
		auto& info = order[i];
		auto& ring = rings[info.index];
		parents.query_in_box(info.bounds, candidates);
		int parent = -1;
		std::pair<double, double> point;
		bool hasPoint = false;
		for (int j : candidates) {
			if (j <= parent || !order[j].bounds.contains(info.bounds)) {
				continue;
			}
			if (!hasPoint) {
				point = mvtRingInteriorPoint(ring, info.bounds);
				hasPoint = true;
			}
			if (mvtRingContainsPoint(rings[order[j].index], point)) {
				parent = j;
			}
		}
		const bool exterior = parent < 0 || order[parent].outer != parent;
		info.outer = exterior ? i : parent;
		if (exterior) {
			info.lastHole = i;
		} else {
			auto& outer = order[parent];
			order[outer.lastHole].nextHole = i;
			outer.lastHole = i;
		}
		if ((info.area > 0) != exterior) {
			std::reverse(ring.begin(), ring.end());
		}
		parents.insert(i, info.bounds);
	}
	std::vector<coordinates> ordered;
	ordered.reserve(rings.size());
	for (int i = 0; i < ringCount; i++) {
		if (order[i].outer != i) {
			continue;
		}
		for (int j = i; j >= 0; j = order[j].nextHole) {
			ordered.push_back(std::move(rings[order[j].index]));
		}
	}
	rings.swap(ordered);
}

inline void addObjectDataToMapboxVectorTile(vtzero::feature_builder& feature,
	MapDataObject& obj, const std::pair<int, int>& center, const std::string& osmandLayer,
	KeyIdx& keyIdx, ValueIdx& valueIdx, IntValueIdx& intValueIdx) {

	for (const auto& tag : obj.types) {
		feature.add_property(keyIdx(tag.first), valueIdx(tag.second));
	}
	for (const auto& tag : obj.additionalTypes) {
		feature.add_property(keyIdx(tag.first), valueIdx(tag.second));
	}
	// feature.add_property(keyIdx("osmand_layer"), valueIdx(osmandLayer)); // flatten into single layer
	for (const auto& name : obj.namesOrder)
	{
		const auto it = obj.objectNames.find(name);
		if (it != obj.objectNames.end()) {
			feature.add_property(keyIdx(name), valueIdx(it->second));
		}
	}
	// feature.add_property(keyIdx("labelX"), intValueIdx(center.first)); // not supported by MVT renderer
	// feature.add_property(keyIdx("labelY"), intValueIdx(center.second)); // replaced with hide_caption
	feature.add_property(keyIdx("osm_id"), OsmAndObfConstants::getOsmIdFromBinaryMapObjectId(obj.id));
	if (center.first < 0 || center.first >= MVT_TILE_WIDTH || center.second < 0 || center.second >= MVT_TILE_WIDTH) {
		feature.add_property(keyIdx("hide_caption"), valueIdx("yes")); // out-of-tile (later parsed by style)
	}
}

// Temporary workaround until river geometry is fixed in the basemap.
inline bool mvtSkipBasemapRiver(const FoundMapDataObject& found, int dataZoom) {
	if (dataZoom < 9 || found.obj->id >= 0 || !found.ind || !found.obj->contains("waterway", "river")) {
		return false;
	}
	const auto* index = static_cast<const MapIndex*>(found.ind);
	return index->name.find("basemap") != std::string::npos;
}

inline std::string buildMapboxVectorTile(
	std::vector<FoundMapDataObject>& foundMapDataObjects, int x, int y, int mapZoom, int dataZoom) {
	int s = 31 - mapZoom;
	const auto h = 1 << (std::max(s - 1, 0));
	const std::pair<int, int> corner(x << s, y << s);
	const std::pair<int, int> tl(std::max(corner.first - h, 0), std::max(corner.second - h, 0));
	const std::pair<int, int> br(
		static_cast<int>(std::min(((static_cast<int64_t>(x) + 1) << s) + h, static_cast<int64_t>(INT32_MAX))),
		static_cast<int>(std::min(((static_cast<int64_t>(y) + 1) << s) + h, static_cast<int64_t>(INT32_MAX))));
	s -= MVT_TILE_EXTENT_SHIFT;

	vtzero::tile_builder tile;

	vtzero::layer_builder layer{tile, "osmand"};
	KeyIdx key_index(layer);
	ValueIdx value_index(layer);
	IntValueIdx int_value_index(layer);

	std::pair<int, int> center, empty;
	coordinates temp;
	coordinates polygon;
	std::vector<coordinates> polylines;
	auto LABEL_SHIFT = 31 - LABEL_ZOOM_ENCODE;
	for (auto& foundMapDataObject : foundMapDataObjects) {
		const std::string osmandLayers[] = {"tunnel_layer", "ground_layer", "bridge_layer"};
		if (mvtSkipBasemapRiver(foundMapDataObject, dataZoom)) {
			continue;
		}
		auto& obj = *foundMapDataObject.obj;
	    int layer_idx = obj.getSimpleLayer() + 1;
		if (layer_idx < 0 || layer_idx > 2) {
			continue;
		}
		const auto& osmandLayer = osmandLayers[layer_idx];

		auto size = obj.points.size();
		if (size < 1) {
			continue;
		}

		const bool isArea = obj.area;
		const bool isPoint = size == 1;
		bool isCycle = obj.cycle();

        if (isPoint && !isArea) {
			auto p = obj.points[0];
			if (p.first < tl.first || p.first >= br.first || p.second < tl.second || p.second >= br.second) {
				continue;
			}
			vtzero::point_feature_builder feature(layer);
			feature.set_id(obj.id);
	        feature.add_point(scaleToTile(p.first, corner.first, s), scaleToTile(p.second, corner.second, s));
			center.first = scaleToTile(p.first + (obj.labelX * (1 << LABEL_SHIFT)), corner.first, s);
			center.second = scaleToTile(p.second + (obj.labelY * (1 << LABEL_SHIFT)), corner.second, s);
			addObjectDataToMapboxVectorTile(feature, obj, center, osmandLayer, key_index, value_index, int_value_index);
			feature.commit();
		} else if (!isPoint && (isArea || isCycle)) {
			if ((isCycle && size < 4) || size < 3) {
				continue;
			}
			if (dataZoom >= MVT_POLYGON_FILTER_MIN_ZOOM && dataZoom <= MVT_POLYGON_FILTER_MAX_ZOOM) {
				// Use the full outer ring before clipping, as in v1/v2 polygon area filtering.
				const int64_t doubledArea = mvtSignedRingArea2(obj.points);
				const double pixelScale = MVT_TILE_PIXEL_SIZE / static_cast<double>(1ULL << (31 - dataZoom));
				if (std::abs(static_cast<double>(doubledArea)) * 0.5 * pixelScale * pixelScale <= MVT_POLYGON_MIN_SIZE) {
					continue;
				}
			}
			clipPolygonForTile(obj.points, tl, br, corner, s, temp, polygon, center);
			center.first = scaleToTile(center.first + (obj.labelX * (1 << LABEL_SHIFT)), corner.first, s);
			center.second = scaleToTile(center.second + (obj.labelY * (1 << LABEL_SHIFT)), corner.second, s);
			size = polygon.size();
			if (size < 1) {
				continue;
			}
			isCycle = polygon.front() == polygon.back();
			if ((isCycle && size < 4) || size < 3) {
				continue;
			}
			std::vector<coordinates> rings;
			rings.reserve(obj.polygonInnerCoordinates.size() + 1);
			rings.push_back(std::move(polygon));
			for (const auto& ring : obj.polygonInnerCoordinates) {
				clipPolygonForTile(ring, tl, br, corner, s, temp, polygon, empty);
				size = polygon.size();
				if (size < 3) {
					continue;
				}
				isCycle = polygon.front() == polygon.back();
				if (isCycle && size < 4) {
					continue;
				}
				rings.push_back(std::move(polygon));
			}
			mvtNormalizePolygon(rings, !obj.polygonInnerCoordinates.empty());
			if (rings.empty()) {
				continue;
			}
			vtzero::polygon_feature_builder feature(layer);
			feature.set_id(obj.id);
			for (const auto& ring : rings) {
				isCycle = ring.front() == ring.back();
				feature.add_ring(isCycle ? ring.size() : ring.size() + 1);
				for (const auto& p : ring) {
					feature.set_point(p.first, p.second);
				}
				if (!isCycle) {
					feature.set_point(ring.front().first, ring.front().second);
				}
			}
			addObjectDataToMapboxVectorTile(feature, obj, center, osmandLayer, key_index, value_index, int_value_index);
			feature.commit();
		} else if (!isPoint || !isArea) {
			if ((isCycle && size < 3) || size < 2) {
				continue;
			}
			clipPolylineForTile(obj.points, tl, br, corner, s, polylines, center);
			center.first = scaleToTile(center.first + (obj.labelX * (1 << LABEL_SHIFT)), corner.first, s);
			center.second = scaleToTile(center.second + (obj.labelY * (1 << LABEL_SHIFT)), corner.second, s);
			std::unique_ptr<vtzero::linestring_feature_builder> feature;
			bool withSegments = false;
			for (const auto& polyline : polylines) {
				size = polyline.size();
				if (size < 1) {
					continue;
				}
				isCycle = polyline.front() == polyline.back();
				if ((isCycle && size < 3) || size < 2) {
					continue;
				}
				if (!withSegments) {
					feature.reset(new vtzero::linestring_feature_builder(layer));
					feature->set_id(obj.id);
					withSegments = true;
				}
				feature->add_linestring(size);
				for (auto p : polyline) {
					feature->set_point(p.first, p.second);
				}
			}
			if (withSegments) {
				addObjectDataToMapboxVectorTile(*feature, obj, center, osmandLayer, key_index, value_index,
				                                int_value_index);
				feature->commit();
			}
        }
    }
	return tile.serialize();
}

#endif
