#ifndef _OSMAND_HH_ROUTE_PLANNER_CPP
#define _OSMAND_HH_ROUTE_PLANNER_CPP

#include <ctime>
#include "hhRoutePlanner.h"
#include "CommonCollections.h"
#include "Logging.h"
#include "routePlannerFrontEnd.h"
#include "routeResultPreparation.h"
#include "binaryRoutePlanner.h"

const int HHRoutePlanner::PNT_SHORT_ROUTE_START_END = -1000;
const int HHRoutePlanner::MAX_POINTS_CLUSTER_ROUTING = 150000;
const int HHRoutePlanner::ROUTE_POINTS = 11;

// select specifically high cost params
// for example prefer_unpaved has higher cost > avoid_toll param,
// so it's better to select profile with prefer_unpaved shortcuts
const std::unordered_set<std::string> HHRoutePlanner::HIGH_COST_PARAMS =
		{ "prefer_unpaved", "avoid_motorway", "driving_style_prefer_unpaved" };

const std::unordered_set<std::string> HHRoutePlanner::IGNORE_FAILED_UNSUPPORTED_PARAMETERS =
		{ "allow_private" };

HHRoutePlanner::HHRoutePlanner(RoutingContext * ctx) {
	std::vector<SHARED_PTR<HHRouteRegionPointsCtx>> regions;
	initNewContext(ctx, regions);
	hhRouteRegionGroup = std::make_shared<HHRouteRegionsGroup>();
}

HHRoutingConfig * HHRoutePlanner::prepareDefaultRoutingConfig(HHRoutingConfig * c) {
	if (c == nullptr) {
		c = HHRoutingConfig::astar(0);
		// test data for debug swap
		// c = HHRoutingConfig::dijkstra(0);
		// c = HHRoutingConfig::ch();
		// c->preloadSegments();
		c->ROUTE_LAST_MILE = true;
		c->calcDetailed(2);
		// c->calcAlternative();
		// c->gc();
		// c->DEBUG_VERBOSE_LEVEL = 2;
		// c->DEBUG_ALT_ROUTE_SELECTION++;
		c->ALT_EXCLUDE_RAD_MULT_IN = 1;
		c->ALT_EXCLUDE_RAD_MULT = 0.05;
		// c->INITIAL_DIRECTION = 30 / 180.0 * Math.PI;
	}
	return c;
}

SHARED_PTR<HHRoutingContext> HHRoutePlanner::initNewContext(RoutingContext * ctx, std::vector<SHARED_PTR<HHRouteRegionPointsCtx>> & regions) {
	currentCtx = std::make_shared<HHRoutingContext>();
	currentCtx->rctx = ctx;
	if (regions.size() > 0) {
		currentCtx->regions.insert(currentCtx->regions.end(), regions.begin(), regions.end());
	}
	return currentCtx;
}

SHARED_PTR<HHRoutingContext> HHRoutePlanner::selectBestRoutingFiles(int startX, int startY, int endX, int endY,
                                                                    const SHARED_PTR<HHRoutingContext>& hctx,
                                                                    bool strictBestGroupMap) {
	std::vector<SHARED_PTR<HHRouteRegionsGroup>> groups;
	SHARED_PTR<GeneralRouter> router = hctx->rctx->config->router;
	string profile = profileToString(router->getProfile()); // use base profile

	SkRect qr = SkRect::MakeLTRB(std::min(startX, endX), std::min(startY, endY), std::max(startX, endX), std::max(startY, endY));

	const BinaryMapFiles& openFiles = getOpenFilesSnapshot();
	for (const auto& r : openFiles) {
		for (SHARED_PTR<HHRouteIndex> & hhRegion : r->hhIndexes) {
			SkRect * hhRegionRect = hhRegion->getSkRect();
			if (hhRegion->profile == profile && SkRect::Intersects(qr, *hhRegionRect)) {
				double intersect = hhRegion->intersectionArea(qr);
				hhRouteRegionGroup->appendToGroups(hhRegion, r, groups, intersect);
			}
		}
	}
	for (auto & g : groups) {
		g->containsStartEndByBbox = g->contains(startX, startY, hctx) && g->contains(endX, endY, hctx);
		g->containsStartEnd = g->containsStartEndByBbox
			&& g->containsStartEndRegion(hctx->rctx->regionsCoveringStartAndTargets);
		vector<string> params = split_string(g->profileParams, ",");
		matchGroupRoutingParams(params, router, g);
	}
	std::sort(groups.begin(), groups.end(), [](const SHARED_PTR<HHRouteRegionsGroup> o1, const SHARED_PTR<HHRouteRegionsGroup> o2) {
		if (o1->containsStartEnd != o2->containsStartEnd) {
			return o1->containsStartEnd;
		} else if (o1->containsStartEndByBbox != o2->containsStartEndByBbox) {
			// Keep polygon matches first, then prefer endpoint coverage over a newer edition.
			return o1->containsStartEndByBbox;
		} else if (o1->edition != o2->edition) {
			return o1->edition > o2->edition;
		} else if (o1->extraParam != o2->extraParam) {
			return o1->extraParam < o2->extraParam;
		} else if (o1->matchParam != o2->matchParam) {
			return o1->matchParam > o2->matchParam;
		} else if (o1->highCostParam != o2->highCostParam) {
			return o1->highCostParam > o2->highCostParam;
		}
		return o1->sumIntersects < o2->sumIntersects; // higher is better
	});
	if (groups.size() == 0) {
		return nullptr;
	}
	
	auto & bestGroup = groups[0];
	vector<SHARED_PTR<HHRouteRegionPointsCtx>> regions;
	for(short mapId = 0; mapId < bestGroup->regions.size(); mapId++) {
		auto & params = bestGroup->regions.at(mapId)->profileParams;
		auto it = find(params.begin(), params.end(), bestGroup->profileParams);
		if (it != params.end()) {
			int rProf = (int) (it - params.begin());
			SHARED_PTR<HHRouteRegionPointsCtx> reg = std::make_shared<HHRouteRegionPointsCtx>(mapId, bestGroup->regions.at(mapId), bestGroup->readers.at(mapId), rProf);
			regions.push_back(reg);
		}
	}
	
	bool allMatched = true;
	for (auto & r : regions) {
		bool match = false;
		for (auto & p : currentCtx->regions) {
			if (p->file == r->file && p->fileRegion == r->fileRegion && p->routingProfile == r->routingProfile) {
				match = true;
				break;
			}
		}
		if (!match) {
			allMatched = false;
			break;
		}
	}

	if (allMatched) {
		return currentCtx;
	}

	if (strictBestGroupMap && groups.size() > 1) {
		for (SHARED_PTR<HHRouteRegionPointsCtx> reg : regions) {
			if (std::find(hctx->rctx->mapIndexReaderFilter.begin(), hctx->rctx->mapIndexReaderFilter.end(), reg->file) == hctx->rctx->mapIndexReaderFilter.end()) {
				hctx->rctx->mapIndexReaderFilter.push_back(reg->file);
			}
		}
	}
	hctx->rctx->hhHasUnsupportedParameters = bestGroup->unsupportedParams > 0;
	return initNewContext(hctx->rctx, regions);
}

void HHRoutePlanner::matchGroupRoutingParams(const std::vector<std::string> & hhParams,
		const SHARED_PTR<GeneralRouter> & router, const SHARED_PTR<HHRouteRegionsGroup> & group) const {
	std::vector<string> routerParams = router->serializeParameterValues(router->getParameterValues());

	for (const string & p : hhParams) {
		if (p.empty()) {
			continue;
		}
		if (std::find(routerParams.begin(), routerParams.end(), p) == routerParams.end()) {
			group->extraParam++;
		} else {
			if (HIGH_COST_PARAMS.count(p)) {
				group->highCostParam++;
			}
			group->matchParam++;
		}
	}

	UNORDERED_map<string, RoutingParameter> & parameters = router->getParameters();
	for (const string & keyVal : routerParams) {
		string key = split_string(keyVal, "=")[0];
		auto paramIt = parameters.find(key);
		if (paramIt == parameters.end()
				|| IGNORE_FAILED_UNSUPPORTED_PARAMETERS.count(key)
				|| std::find(hhParams.begin(), hhParams.end(), keyVal) != hhParams.end()) {
			continue;
		}
		const RoutingParameter & param = paramIt->second;
		double doubleValue = 0;
		bool booleanValue = true;
		if (keyVal.find("=") != string::npos) {
			string value = split_string(keyVal, "=")[1];
			if (value == "true" || value == "false") {
				booleanValue = value == "true";
			} else {
				doubleValue = OsmAndAlgorithms::parseNumberSilently<double>(value, 0);
			}
		}
		if (param.type == RoutingParameterType::BOOLEAN && booleanValue == param.defaultBoolean) {
			continue;
		}
		if (param.type == RoutingParameterType::NUMERIC && doubleValue == param.defaultNumeric) {
			continue;
		}
		group->unsupportedParams++;
	}
}

MAP_VECTORS_NETWORK_DB_POINTS HHRoutePlanner::groupByClusters( UNORDERED_map<int64_t, NetworkDBPoint *> & pointsById, bool out) {
	MAP_VECTORS_NETWORK_DB_POINTS res;
	UNORDERED_map<int64_t, NetworkDBPoint *>::iterator it;
	for (it = pointsById.begin(); it != pointsById.end(); it++) {
		NetworkDBPoint * p = it->second;
		int cid = out ? p->clusterId : p->dualPoint->clusterId;
		if (res.find(cid) == res.end()) {
			std::vector<NetworkDBPoint *> v;
			res.insert(std::pair<int64_t, std::vector<NetworkDBPoint *>>(cid, v));
		}
		res.find(cid)->second.push_back(p);
	}
	
	for (auto iterator = res.begin(); iterator != res.end(); ++iterator) {
		auto & l = iterator->second;
		std::sort(l.begin(), l.end(), [](const NetworkDBPoint * lhs, const NetworkDBPoint * rhs) {
			return lhs->index < rhs->index;
		});
	}
	return res;
}

int64_t HHRoutePlanner::calculateRoutePointInternalId(int64_t id, int32_t pntId, int32_t nextPntId) const {
	int32_t positive = nextPntId - pntId;
	return (id << ROUTE_POINTS) + (pntId << 1) + (positive > 0 ? 1 : 0);
}

int64_t HHRoutePlanner::calculateRoutePointInternalId(const SHARED_PTR<RouteDataObject> & road, int32_t pntId, int32_t nextPntId) const {
	int32_t positive = nextPntId - pntId;
	int pntLen = road->getPointsLength();
	if (positive < 0) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Error, "Check only positive segments are in calculation (hhRoutePlanner) [Native]");
		return -1;
	}
	if (pntId < 0 || nextPntId < 0 || pntId >= pntLen || nextPntId >= pntLen ||
		(positive != -1 && positive != 1) || pntLen > (1 << ROUTE_POINTS)) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Error, "Assert failed");
		return -1;
	}
	return (road->getId() << ROUTE_POINTS) + (pntId << 1) + (positive > 0 ? 1 : 0);
}

SHARED_PTR<HHRoutingContext> HHRoutePlanner::initHCtx(HHRoutingConfig * c, int startX, int startY, int endX, int endY) {
	SHARED_PTR<HHRoutingContext> hctx = currentCtx;
	SHARED_PTR<RouteCalculationProgress> progress = hctx->rctx->progress;
	progress->hhIteration(RouteCalculationProgress::HHIteration::SELECT_REGIONS);

	hctx = selectBestRoutingFiles(startX, startY, endX, endY, hctx, c->STRICT_BEST_GROUP_MAPS);
	
	if (hctx == nullptr) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "No files found for routing");
		return hctx;
	}
	if (c->STATS_VERBOSE_LEVEL > 0) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Selected files: %s", (hctx == nullptr ? " NULL " : hctx->getRoutingInfo().c_str()));
	}
	
	hctx->stats = RoutingStats();
	hctx->config = c;
	hctx->startX = startX;
	hctx->startY = startY;
	hctx->endX = endX;
	hctx->endY = endY;

	hctx->clearVisited();
	if (hctx->initialized) {
		return hctx;
	}
			
	OsmAnd::ElapsedTimer timer;
	timer.Restart();
	progress->hhIteration(RouteCalculationProgress::HHIteration::LOAD_POINTS);
	if (c->STATS_VERBOSE_LEVEL > 0) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Loading points... ");
	}
	hctx->pointsById = hctx->loadNetworkPoints();
	hctx->stats.loadPointsTime += timer.GetElapsedMs();
	timer.Restart();
	if (c->STATS_VERBOSE_LEVEL > 0) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, " %zu - %.2fms\n", hctx->pointsById.size(), hctx->stats.loadPointsTime);
	}
	UNORDERED_map<int64_t, NetworkDBPoint *>::iterator it;
	for (it = hctx->pointsById.begin(); it != hctx->pointsById.end(); it++) {
		it->second->markSegmentsNotLoaded();
	}
	hctx->clusterOutPoints = groupByClusters(hctx->pointsById, true);
	hctx->clusterInPoints  = groupByClusters(hctx->pointsById, false);
	for (it = hctx->pointsById.begin(); it != hctx->pointsById.end(); it++) {
		NetworkDBPoint * pnt = it->second;
		int64_t pos = calculateRoutePointInternalId(pnt->roadId, pnt->start, pnt->end);
		LatLon latlon = pnt->getPoint();
		hctx->pointsRect.registerObject(latlon.lat, latlon.lon, pnt);
		hctx->boundaries.insert(std::pair<int64_t, SHARED_PTR<RouteSegment>>(pos, nullptr));
		hctx->pointsByGeo.insert(std::pair<int64_t, NetworkDBPoint *>(pos, pnt));
		hctx->regions[pnt->mapId]->pntsByFileId.insert(std::pair<int64_t, NetworkDBPoint *>(pnt->fileId, pnt));
	}
	if (DEBUG_VERBOSE_LEVEL > 0) {
		hctx->pointsRect.printStatsDistribution("Points distributed");
	}
	hctx->initialized = true;
	hctx->stats.loadPointsTime += timer.GetElapsedMs();
	if (c->STATS_VERBOSE_LEVEL > 0) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, " %zu - %.2f ms\n", hctx->pointsById.size(), hctx->stats.loadPointsTime);
	}
	return hctx;
}

HHNetworkRouteRes * HHRoutePlanner::cancelledStatus() const {
	if (currentCtx != nullptr && currentCtx->rctx != nullptr && currentCtx->rctx->progress != nullptr) {
		currentCtx->rctx->progress->raiseFastRoutingStatus(FastRoutingState::CANCELLED);
	}
	return new HHNetworkRouteRes("Routing was cancelled.");
}

HHNetworkRouteRes * HHRoutePlanner::runRouting(int startX, int startY, int endX, int endY, HHRoutingConfig * config) {
	countryDetailedSegments.clear();
	auto & progress = currentCtx->rctx->progress;
	OsmAnd::ElapsedTimer timer;
	OsmAnd::ElapsedTimer overallTimer;
	overallTimer.Start();
	int SL = config->STATS_VERBOSE_LEVEL;
	config = prepareDefaultRoutingConfig(config);
	SHARED_PTR<HHRoutingContext> hctx = initHCtx(config, startX, startY, endX, endY);
	if (hctx == nullptr) {
		if (progress != nullptr) {
			progress->raiseFastRoutingStatus(FastRoutingState::FAILED_NO_HH_ROUTING_DATA);
		}
		HHNetworkRouteRes * res = new HHNetworkRouteRes("Files for hh routing were not initialized. Route couldn't be calculated.");
		return res;
	}
	if (progress != nullptr && progress->hasMixedOrMissingMaps()) {
		maxStartEndReiterations = config->MAX_START_END_REITERATIONS_WITH_MISSING_MAPS;
		maxCountReiteration = config->MAX_COUNT_REITERATION_WITH_MISSING_MAPS;
	} else {
		maxStartEndReiterations = config->MAX_START_END_REITERATIONS;
		maxCountReiteration = config->MAX_COUNT_REITERATION;
	}
	filterPointsBasedOnConfiguration(hctx);
	
	OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Routing %.5f %.5f -> %.5f %.5f (HC %d, dir %d)",
					  get31LatitudeY(startY), get31LongitudeX(startX),
					  get31LatitudeY(endY), get31LongitudeX(endX),
					  (int) config->HEURISTIC_COEFFICIENT, (int) config->DIJKSTRA_DIRECTION);
	UNORDERED_map<int64_t, NetworkDBPoint *> stPoints;
	UNORDERED_map<int64_t, NetworkDBPoint *> endPoints;
	// avoid overwriting progress
	if (hctx->rctx->progress == nullptr) {
		hctx->rctx->progress = std::make_shared<RouteCalculationProgress>();
	}
	progress->hhIteration(RouteCalculationProgress::HHIteration::START_END_POINT);
	findFirstLastSegments(hctx, startX, startY, endX, endY, stPoints, endPoints);
	incorrectCostAtStartEnd = false;
	HHNetworkRouteRes * route = nullptr;
	bool recalc = false;
	double firstIterationTime = 0;
	int iteration = 0;
	int calcCount = 0;
	do {
		timer.Restart();
		progress->hhUpdateCalcCounter(calcCount);
		progress->hhIteration(calcCount == 0 ? RouteCalculationProgress::HHIteration::ROUTING : RouteCalculationProgress::HHIteration::RECALCULATION);
		iteration++;
		if (recalc && firstIterationTime == 0) {
			if (DEBUG_VERBOSE_LEVEL > 0) {
				OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Recalculating route due to route structure changes...");
			}
			firstIterationTime = hctx->stats.routingTime;
		}
		NetworkDBPoint * finalPnt = runRoutingPointsToPoints(hctx, stPoints, endPoints);
		if (finalPnt == nullptr) {
			progress->failFastRoutingStatus(hctx->rctx->hhHasUnsupportedParameters);
			OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "finalPnt is null (stop)");
			return new HHNetworkRouteRes("No finalPnt found (points might be filtered by params)");
		}
		if (progress->isCancelled()) {
			return cancelledStatus();
		}
		route = createRouteSegmentFromFinalPoint(hctx, finalPnt);
		double time = timer.GetElapsedMs();
		if (!recalc || DEBUG_VERBOSE_LEVEL > 0) {
			OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Routing... %zu segments, cost %.2f, %.f ms", route->segments.size(), route->getHHRoutingTime(), time);
		}
		progress->hhIteration(calcCount == 0 ? RouteCalculationProgress::HHIteration::DETAILED : RouteCalculationProgress::HHIteration::RECALCULATION);
		timer.Restart();
		recalc = retrieveSegmentsGeometry(hctx, route, hctx->config->ROUTE_ALL_SEGMENTS, progress);
		if (progress->isCancelled()) {
			return cancelledStatus();
		}
		time = timer.GetElapsedMs();
		if (firstIterationTime == 0 || DEBUG_VERBOSE_LEVEL > 0) {
			OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Parse detailed route segments... %.f ms", time);
		}
		hctx->stats.routingTime += time;
		calcCount++;
		if (recalc) {
			if (calcCount > maxCountReiteration) {
				progress->failFastRoutingStatus(hctx->rctx->hhHasUnsupportedParameters);
				OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Too many recalculations (stop)");
				HHNetworkRouteRes * res = new HHNetworkRouteRes("Too many recalculations (outdated maps or unsupported parameters).");
				return res;
			}
			hctx->clearVisited(stPoints, endPoints);
			delete route;
			route = nullptr;
		}
	} while (route == nullptr);
	
	if (firstIterationTime > 0 && DEBUG_VERBOSE_LEVEL == 0 && SL > 0) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Parse detailed route segments... %d iterations, %.f ms", iteration, hctx->stats.routingTime - firstIterationTime);
	}
	
	double altRoutes = 0;
	if (hctx->config->CALC_ALTERNATIVES) {
		progress->hhIteration(RouteCalculationProgress::HHIteration::ALTERNATIVES);
		timer.Restart();
		calcAlternativeRoute(hctx, route, stPoints, endPoints, progress);
		hctx->stats.altRoutingTime += timer.GetElapsedMs();
		hctx->stats.routingTime += hctx->stats.altRoutingTime;
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Alternative routes... %zu %.f ms", route->altRoutes.size(), hctx->stats.altRoutingTime);
		timer.Restart();
		for (HHNetworkRouteRes * alt : route->altRoutes) {
			retrieveSegmentsGeometry(hctx, alt, hctx->config->ROUTE_ALL_ALT_SEGMENTS, progress);
			if (progress->isCancelled()) {
				return cancelledStatus();
			}
		}
		altRoutes = timer.GetElapsedMs();
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Alternative routes (retrieveSegmentsGeometry) %.f ms", altRoutes);
	}
	
	if (hctx->config->USE_GC_MORE_OFTEN) {
		hctx->unloadAllConnections();
	}
	
	timer.Restart();
	prepareRouteResults(hctx, route, startX, startY, endX, endY);
	hctx->stats.prepTime += timer.GetElapsedMs();

	OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Prepare results (turns, alt routes)... prepTime %.f ms", hctx->stats.prepTime);
	OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info,
					  "Found final route - cost %.2f (detailed %.2f, %.1f%%), %zu depth ( first met %d, visited %d (%d unique) of %d added vertices )",
					  route->getHHRoutingTime(), route->getHHRoutingDetailed(), 100 * (1 - route->getHHRoutingDetailed() / (route->getHHRoutingTime() + 0.01)),
					  route->segments.size(), hctx->stats.firstRouteVisitedVertices, hctx->stats.visitedVertices, hctx->stats.uniqueVisitedVertices,
					  hctx->stats.addedVertices);
	hctx->stats.prepTime += altRoutes;
	
	if (progress->isCancelled()) {
		return cancelledStatus();
	}

	// prepareResult() will be called by searchRoute() (HH-ios)

	printResults(hctx->rctx, startX, startY, endX, endY, route->detailed);

	OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info,
		"Routing %d ms: load/filter points %.f ms, last mile %.f ms, routing %.f ms (queue  - %.f ms, %.f ms - %d edges), prep result %.f ms (selected %s)",
					(int)overallTimer.GetElapsedMs(), hctx->stats.loadPointsTime, hctx->stats.searchPointsTime,
					hctx->stats.routingTime, hctx->stats.addQueueTime + hctx->stats.pollQueueTime,
					hctx->stats.loadEdgesTime, hctx->stats.loadEdgesCnt, hctx->stats.prepTime,
					hctx->getRoutingInfo().c_str());
	progress->raiseFastRoutingStatus(FastRoutingState::SUCCESS);

	return route;
}

HHNetworkRouteRes * HHRoutePlanner::prepareRouteResults(const SHARED_PTR<HHRoutingContext> & hctx, HHNetworkRouteRes * route, int startX, int startY, int endX, int endY) {
	route->stats = hctx->stats;
	SHARED_PTR<RouteSegmentResult> straightLine = nullptr;
	for(int routeSegmentInd = 0; routeSegmentInd < route->segments.size(); routeSegmentInd++ ) {
		HHNetworkSegmentRes & routeSegment = route->segments[routeSegmentInd];
		NetworkDBSegment * s = routeSegment.segment;
		if (routeSegment.list.size() > 0) {
			if (straightLine != nullptr) {
				route->detailed.push_back(straightLine);
				straightLine = nullptr;
			}
			if (routeSegmentInd > 0) {
				SHARED_PTR<RouteSegmentResult> p = routeSegment.list.at(0);
				if (abs(p->getStartPointIndex() - p->getEndPointIndex()) <= 1) {
					routeSegment.list.erase(routeSegment.list.begin() + 0);
				} else {
					p->setStartPointIndex(p->getStartPointIndex() + (p->isForwardDirection() ? +1 : -1));
				}
			}
			route->detailed.insert(route->detailed.end(), routeSegment.list.begin(), routeSegment.list.end());
		} else {
			auto reg = std::make_shared<RoutingIndex>();
			reg->initRouteEncodingRule(0, "highway", "unmatched");
			auto rdo = make_shared<RouteDataObject>(reg);
			rdo->types = { 0 };
			rdo->pointsX = { s->start->startX, s->end->startX };
			rdo->pointsY = { s->start->startY, s->end->startY };
			auto sh = make_shared<RouteDataObject>(reg);
			sh->types = { 0 };
			sh->pointsX = { s->end->startX, s->end->endX };
			sh->pointsY = { s->end->startY, s->end->endY };
			straightLine = make_shared<RouteSegmentResult>(sh, 0, 1);
			route->detailed.push_back(make_shared<RouteSegmentResult>(rdo, 0, 1));
		}
		
		hctx->rctx->progress->routingCalculatedTime += routeSegment.rtTimeDetailed;

		if (DEBUG_VERBOSE_LEVEL >= 1) {
			int segments = (int) routeSegment.list.size();
			if (s == nullptr) {
				if (hctx->config->STATS_VERBOSE_LEVEL > 0) {
					OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info,
									  "First / last segment - %d segments, %.2fs \n",
									  segments, routeSegment.rtTimeDetailed);
				}
			} else {
				if (hctx->config->STATS_VERBOSE_LEVEL > 0) {
					OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info,
									  "\nRoute %d [%d] -> %d [%d] %s - hh dist %.2f s, detail %.2f s (%.1f%%) segments %d ( end %.5f/%.5f - %u ) ",
									  (int)s->start->index, s->start->chInd(), (int)s->end->index, s->end->chInd(), s->shortcut ? "sh" : "bs",
									  s->dist, routeSegment.rtTimeDetailed, 100 * (1 - routeSegment.rtTimeDetailed / s->dist),
									  segments, get31LatitudeY(s->end->startY), get31LongitudeX(s->end->startX), (unsigned int)(s->end->roadId / 64));
				}
			}
		}
	}
	return route;
}

void HHRoutePlanner::findFirstLastSegments(const SHARED_PTR<HHRoutingContext> & hctx, int startX, int startY, int endX, int endY,
										   UNORDERED_map<int64_t, NetworkDBPoint *> & stPoints,
										   UNORDERED_map<int64_t, NetworkDBPoint *> & endPoints) {
	OsmAnd::ElapsedTimer timer;
	timer.Start();
	if (hctx->config->STATS_VERBOSE_LEVEL > 0) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Finding first / last segments...");
	}
	// auto planner = std::shared_ptr<RoutePlannerFrontEnd>();
	int startReiterate = -1, endReiterate = -1;
	bool found = false;
	hctx->rctx->progress->hhIterationProgress(0.00); // %
	SHARED_PTR<RouteSegmentPoint> startPnt = findRouteSegment(startX, startY, hctx->rctx, false);
	if (startPnt == nullptr) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Warning, "Start point was not found (hhRoutePlanner) [Native]");
		return;
	}
	hctx->rctx->progress->hhIterationProgress(0.25); // %
	SHARED_PTR<RouteSegmentPoint> endPnt = findRouteSegment(endX, endY, hctx->rctx, false);
	if (endPnt == nullptr) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Warning, "End point was not found (hhRoutePlanner) [Native]");
		return;
	}
	vector<SHARED_PTR<RouteSegmentPoint>> stOthers = startPnt->others;//copy
	vector<SHARED_PTR<RouteSegmentPoint>> endOthers = endPnt->others;
	do {
		if (startReiterate + endReiterate >= maxStartEndReiterations) {
			break;
		}
		UNORDERED_map<int64_t, NetworkDBPoint *>::iterator it;
		for (it = stPoints.begin(); it != stPoints.end(); it++) {
			it->second->clearRouting();
		}
		stPoints.clear();
		for (it = endPoints.begin(); it != endPoints.end(); it++) {
			it->second->clearRouting();
		}
		endPoints.clear();
		auto startP = startPnt;//copy
		if (startReiterate >= 0) {
			if (startReiterate < stOthers.size()) {
				startP = stOthers.at(startReiterate);
			} else {
				break;
			}
		}
		auto endP = endPnt;//copy
		if (endReiterate >= 0) {
			//Java if (endOthers != null ...)
			if (endReiterate < endOthers.size()) {
				endP = endOthers.at(endReiterate);
			} else {
				break;
			}
		}
		double prev = hctx->rctx->config->initialDirection;
		hctx->rctx->config->initialDirection = hctx->config->INITIAL_DIRECTION;
		hctx->boundaries.insert(std::pair<int64_t, SHARED_PTR<RouteSegment>>(calcRPId(endP, endP->getSegmentEnd(), endP->getSegmentStart()), nullptr));
		hctx->boundaries.insert(std::pair<int64_t, SHARED_PTR<RouteSegment>>(calcRPId(endP, endP->getSegmentStart(), endP->getSegmentEnd()), nullptr));
		hctx->rctx->progress->hhIterationProgress(0.50); // %
		initStart(hctx, startP, false, stPoints);
		hctx->rctx->config->initialDirection = prev;
		if (stPoints.empty()) {
			LatLon l = startP->getPreciseLatLon();
			auto & r = startP->road;
			if (hctx->config->STATS_VERBOSE_LEVEL > 0) {
				OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Reiterate with next start point: %d (%.5f %.5f): %u %s",
								  startP->segmentStart, l.lat, l.lon, (unsigned int)(r->getId() / 64), r->getName().c_str());
			}
			startReiterate++;
			found = false;
			continue;
		}
		hctx->boundaries.erase(calcRPId(endP, endP->getSegmentEnd(), endP->getSegmentStart()));
		hctx->boundaries.erase(calcRPId(endP, endP->getSegmentStart(), endP->getSegmentEnd()));
		it = stPoints.find(PNT_SHORT_ROUTE_START_END);
		if (it != stPoints.end()) {
			endPoints.insert(std::pair<int64_t, NetworkDBPoint *>(PNT_SHORT_ROUTE_START_END, it->second));
		}
		hctx->rctx->progress->hhIterationProgress(0.75); // %
		initStart(hctx, endP, true, endPoints);
		if (endPoints.empty()) {
			LatLon l = endP->getPreciseLatLon();
			auto & r = endP->road;
			if (hctx->config->STATS_VERBOSE_LEVEL > 0) {
				OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Reiterate with next end point: %d (%.5f %.5f): %u %s",
								  endP->segmentStart, l.lat, l.lon, (unsigned int)(r->getId() / 64), r->getName().c_str());
			}
			endReiterate++;
			found = false;
			continue;
		}
		found = true;
	} while (!found);
	hctx->stats.searchPointsTime = timer.GetElapsedMs();
	if (hctx->config->STATS_VERBOSE_LEVEL > 0) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Finding first (%zu) / last (%zu) segments...%.2f ms\n", stPoints.size(), endPoints.size(), hctx->stats.searchPointsTime);
	}
	timer.Disable();
}

int64_t HHRoutePlanner::calcRPId(const SHARED_PTR<RouteSegmentPoint> & p, int pntId, int nextPntId) const {
	return calculateRoutePointInternalId(p->getRoad()->getId(), pntId, nextPntId);
}

int64_t HHRoutePlanner::calcRPId(const SHARED_PTR<RouteSegment> & p, int pntId, int nextPntId) const {
	return calculateRoutePointInternalId(p->getRoad()->getId(), pntId, nextPntId);
}

UNORDERED_map<int64_t, NetworkDBPoint *> HHRoutePlanner::initStart(const SHARED_PTR<HHRoutingContext> & hctx, const SHARED_PTR<RouteSegmentPoint> & s,
																   bool reverse, UNORDERED_map<int64_t, NetworkDBPoint *> & pnts) {
	if (!hctx->config->ROUTE_LAST_MILE) {
		// simple method to calculate without detailed maps
		double startLat = get31LatitudeY(!reverse? hctx->startY : hctx->endY);
		double startLon = get31LongitudeX(!reverse? hctx->startX : hctx->endX);
		double rad = 10000;
		float spd = hctx->rctx->config->router->getMinSpeed();
		while (rad < 300000 && pnts.empty()) {
			rad = rad * 2;
			std::vector<NetworkDBPoint *> pntSelect = hctx->pointsRect.getClosestObjects(startLat, startLon, rad);
			// limit by cluster
			int cid = pntSelect.at(0)->clusterId;
			for (auto & pSelect : pntSelect) {
				if (pSelect->clusterId != cid) {
					continue;
				}
				auto & pnt = reverse ? pSelect->dualPoint : pSelect;
				auto l = pnt->getPoint();
				double cost = getDistance(l.lat, l.lon, startLat, startLon) / spd;
				pnt->setCostParentRt(reverse, cost + hctx->distanceToEnd(reverse, pnt), nullptr, cost);
				pnts.insert(std::pair<int64_t, NetworkDBPoint *>(pnt->index, pnt));
			}
		}
		return pnts;
	}
	
	if (s == nullptr) {
		return pnts;
	}
	
	int64_t uniDirRouteIntId = calcUniDirRoutePointInternalId(s);
	if (uniDirRouteIntId == -1) {
		return pnts;
	}
	auto findIt = hctx->pointsByGeo.find(uniDirRouteIntId);
	if (findIt != hctx->pointsByGeo.end()) {
		NetworkDBPoint * finitePnt = findIt->second;
		// start / end point is directly on a network point
		double plusCost = 0, negCost = 0;
		if (hctx->rctx->config->initialDirection != NO_DIRECTION) {
			double diff = s->getRoad()->directionRoute(s->getSegmentStart(), s->isPositive()) - hctx->rctx->config->initialDirection;
			if (std::abs(alignAngleDifference(diff - M_PI)) <= M_PI / 3) {
				plusCost += hctx->rctx->config->penaltyForReverseDirection;
			}
			diff = s->getRoad()->directionRoute(s->getSegmentEnd(), !s->isPositive()) - hctx->rctx->config->initialDirection;
			if (std::abs(alignAngleDifference(diff - M_PI)) <= M_PI / 3) {
				negCost += hctx->rctx->config->penaltyForReverseDirection;
			}
		}
		finitePnt->setDistanceToEnd(reverse, hctx->distanceToEnd(reverse, finitePnt));
		finitePnt->setCostParentRt(reverse, plusCost, nullptr, plusCost);
		pnts.insert(std::pair<int64_t, NetworkDBPoint *>(finitePnt->index, finitePnt));
		NetworkDBPoint * dualPoint =  finitePnt->dualPoint;
		dualPoint->setDistanceToEnd(reverse, hctx->distanceToEnd(reverse, dualPoint));
		dualPoint->setCostParentRt(reverse, negCost, nullptr, negCost);
		pnts.insert(std::pair<int64_t, NetworkDBPoint *>(dualPoint->index, dualPoint));
		return pnts;
	}
	int savedMaxVisited = hctx->rctx->config->MAX_VISITED;
	int savedPlanRoadDirectrion = hctx->rctx->config->planRoadDirection;
	float savedHeuristicCoefficient = hctx->rctx->config->heurCoefficient;
	hctx->rctx->config->MAX_VISITED = MAX_POINTS_CLUSTER_ROUTING;
	hctx->rctx->config->planRoadDirection = reverse ? -1 : 1;
	hctx->rctx->config->heurCoefficient = 0; // dijkstra
	hctx->rctx->unloadAllData(); // needed for proper multidijsktra work
	std::vector<SHARED_PTR<RouteSegment>> frs = searchRouteInternal(hctx->rctx, reverse ? nullptr : s, reverse ? s : nullptr, hctx->boundaries, {});
	hctx->rctx->config->heurCoefficient = savedHeuristicCoefficient;
	hctx->rctx->config->planRoadDirection = savedPlanRoadDirectrion;
	hctx->rctx->config->MAX_VISITED = savedMaxVisited;
	if (!frs.empty()) {
		std::set<int64_t> set;
		for (auto & o : frs) {
			// duplicates are possible as alternative routes
			int64_t pntId = calculateRoutePointInternalId(o->getRoad()->getId(),
							reverse ? o->getSegmentEnd() : o->getSegmentStart(),
							reverse ? o->getSegmentStart() : o->getSegmentEnd());
			if (set.insert(pntId).second) {
				NetworkDBPoint * pnt;
				auto it = hctx->pointsByGeo.find(pntId);
				if (it == hctx->pointsByGeo.end()) {
					it = pnts.find(PNT_SHORT_ROUTE_START_END);
					if (it != pnts.end()) {
						continue;
					}
					pnt = hctx->createNetworkDBPoint();
					pnt->index = PNT_SHORT_ROUTE_START_END;
					pnt->roadId = o->getRoad()->getId();
					pnt->start = o->getSegmentStart();
					pnt->end = o->getSegmentEnd();
					pnt->startX = o->getStartPointX();
					pnt->endX = o->getEndPointX();
					pnt->startY = o->getStartPointY();
					pnt->endY = o->getEndPointY();
					int x = reverse ? hctx->startX : hctx->endX;
					int y = reverse ? hctx->startY : hctx->endY;
					SHARED_PTR<RouteSegmentPoint> road =
						RoutePlannerFrontEnd::calcPreciseRouteSegmentPoint(o->getRoad(), x, y);
					if (road) {
						o->distanceFromStart += calculatePreciseStartTime(hctx->rctx, road->preciseX, road->preciseY, o);
					}
				} else {
					float obstacle = hctx->rctx->config->router->defineRoutingObstacle(
						o->getRoad(), o->getSegmentStart(), o->getSegmentStart() > o->getSegmentEnd());
					if (obstacle < 0) {
						continue;
					}
					o->distanceFromStart += calcRoutingSegmentTimeOnlyDist(hctx->rctx->config->router, o) / 2 + obstacle;
					pnt = it->second;
				}
				if (pnt->rt(reverse)->rtCost != 0) {
					OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Error, "Illegal state exception (hhRoutePlanner) [Native]");
					return pnts;
				}
				pnt->setDistanceToEnd(reverse,
				                      pnt->index == PNT_SHORT_ROUTE_START_END ? 0 : hctx->distanceToEnd(reverse, pnt));
				pnt->setDetailedParentRt(reverse, o);
				pnts.insert(std::pair<int64_t, NetworkDBPoint *>(pnt->index, pnt));
			}
		}
	}
	if (hctx->config->USE_GC_MORE_OFTEN) {
		hctx->rctx->unloadAllData();
	}
	return pnts;
}

int64_t HHRoutePlanner::calcUniDirRoutePointInternalId(const SHARED_PTR<RouteSegmentPoint> & segm) const {
	if (segm->getSegmentStart() < segm->getSegmentEnd()) {
		return calculateRoutePointInternalId(segm->getRoad(), segm->getSegmentStart(), segm->getSegmentEnd());
	} else {
		return calculateRoutePointInternalId(segm->getRoad(), segm->getSegmentEnd(), segm->getSegmentStart());
	}
}

HHNetworkRouteRes * HHRoutePlanner::createRouteSegmentFromFinalPoint(const SHARED_PTR<HHRoutingContext> & hctx, NetworkDBPoint * pnt) {
	HHNetworkRouteRes * route = new HHNetworkRouteRes();
	if (pnt != nullptr) {
		NetworkDBPoint * itPnt = pnt;
		route->uniquePoints.insert(itPnt->index);
		while (itPnt->rt(true)->rtRouteToPoint != nullptr) {
			NetworkDBPoint * nextPnt = itPnt->rt(true)->rtRouteToPoint;
			hctx->loadNetworkSegmentPoint(nextPnt, true);
			nextPnt->edgesEdited = true; // route keeps pointer to edge
			NetworkDBSegment * segment = nextPnt->getSegment(itPnt, false);
			HHNetworkSegmentRes res(segment);
			res.rtTimeDetailed = res.rtTimeHHSegments = segment->dist;
			route->segments.push_back(res);
			itPnt = nextPnt;
			route->uniquePoints.insert(itPnt->index);
		}
		
		if (itPnt->rt(true)->rtDetailedRoute != nullptr) {
			HHNetworkSegmentRes res(nullptr);
			res.list = convertFinalSegmentToResults(hctx->rctx, itPnt->rt(true)->rtDetailedRoute);
			res.rtTimeDetailed = res.rtTimeHHSegments = itPnt->rt(true)->rtDetailedRoute->distanceFromStart;
			route->segments.push_back(res);
		}
		std::reverse(route->segments.begin(), route->segments.end());
		itPnt = pnt;
		while (itPnt->rt(false)->rtRouteToPoint != nullptr) {
			NetworkDBPoint * nextPnt = itPnt->rt(false)->rtRouteToPoint;
			hctx->loadNetworkSegmentPoint(nextPnt, false);
			nextPnt->edgesEdited = true; // route keeps pointer to edge
			NetworkDBSegment * segment = nextPnt->getSegment(itPnt, true);
			HHNetworkSegmentRes res(segment);
			res.rtTimeDetailed = res.rtTimeHHSegments = segment->dist;
			route->segments.push_back(res);
			itPnt = nextPnt;
			route->uniquePoints.insert(itPnt->index);
		}
		if (itPnt->rt(false)->rtDetailedRoute != nullptr) {
			HHNetworkSegmentRes res(nullptr);
			res.list = convertFinalSegmentToResults(hctx->rctx, itPnt->rt(false)->rtDetailedRoute);
			res.rtTimeDetailed = res.rtTimeHHSegments = itPnt->rt(false)->rtDetailedRoute->distanceFromStart;
			route->segments.push_back(res);
		}
		std::reverse(route->segments.begin(), route->segments.end());
	}
	return route;
}

void HHRoutePlanner::recalculateNetworkCluster(const SHARED_PTR<HHRoutingContext> & hctx, NetworkDBPoint * start) {
	hctx->rctx->config->planRoadDirection = 1;
	hctx->rctx->config->heurCoefficient = 0;
	// SPEEDUP: Speed up by just clearing visited
	hctx->rctx->unloadAllData(); // needed for proper multidijsktra work
	SHARED_PTR<RouteSegmentPoint> s = loadPoint(hctx->rctx, start);
	if (s == nullptr) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Warning,
		                  "HH recalculateNetworkCluster: loadPoint() is NULL for Point %u (%u %d-%d)",
		                  (unsigned int)(start->index), (unsigned int)(start->roadId / 64), start->start, start->end);
		return;
	}
	//hctx->rctx->progress = std::make_shared<RouteCalculationProgress>(); // we should reuse same progress for cancellation
	hctx->rctx->config->MAX_VISITED = MAX_POINTS_CLUSTER_ROUTING * 2;
	int64_t ps = calcRPId(s, s->getSegmentStart(), s->getSegmentEnd());
	int64_t ps2 = calcRPId(s, s->getSegmentEnd(), s->getSegmentStart());
	std::vector<int64_t> excludedKeys = {ps, ps2};
	auto frs = searchRouteInternal(hctx->rctx, s, nullptr, hctx->boundaries, excludedKeys);
	hctx->rctx->config->MAX_VISITED = -1;
	UNORDERED_map<int64_t, SHARED_PTR<RouteSegment>> resUnique;
	if (frs.size() > 0) {
		for (auto & o : frs) {
			int64_t pntId = calculateRoutePointInternalId(o->getRoad()->getId(), o->getSegmentStart(), o->getSegmentEnd());
			auto it = resUnique.find(pntId);
			if (it != resUnique.end()) {
				if (it->second->getDistanceFromStart() > o->getDistanceFromStart()) {
					//TODO write expand log
					//OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, resUnique.get(pntId) + " > " + o + " - " + s);
				}
			} else {
				resUnique.insert(std::pair<int64_t, SHARED_PTR<RouteSegment>>(pntId, o));
				auto it = hctx->pointsByGeo.find(calcRPId(o, o->getSegmentStart(), o->getSegmentEnd()));
				if (it == hctx->pointsByGeo.end()) {
					OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Error, "Error calculations new final boundary not found");
					continue;
				}
				NetworkDBPoint * p = it->second;
				p->startX = o->getStartPointX();
				p->startY = o->getStartPointY();
				p->endX = o->getEndPointX();
				p->endY = o->getEndPointY();
				float routeTime = o->getDistanceFromStart() + calcRoutingSegmentTimeOnlyDist(hctx->rctx->config->router, o) / 2 + 1;
				hctx->loadNetworkSegmentPoint(start, false);
				hctx->loadNetworkSegmentPoint(p, true);
				start->edgesEdited = p->edgesEdited = true; // new edges could be added
				NetworkDBSegment * c = start->getSegment(p, true);
				if (c != nullptr) {
					c->editDist(routeTime);
				} else {
					start->connected.push_back(hctx->createNetworkDBSegment(start, p, routeTime, true, false));
				}
				NetworkDBSegment * co = p->getSegment(start, false);
				if (co != nullptr) {
					co->editDist(routeTime);
				} else {
					p->connectedReverse.push_back(hctx->createNetworkDBSegment(start, p, routeTime, false, false));
				}
			}
		}
	}
	
	hctx->loadNetworkSegmentPoint(start, false);
	for (NetworkDBSegment * c : start->connected) {
		auto it = resUnique.find(calculateRoutePointInternalId(c->end->roadId, c->end->start, c->end->end));
		if (it == resUnique.end()) {
			c->editDist(-1); // disable as not found
			hctx->loadNetworkSegmentPoint(c->end, true);
			NetworkDBSegment * co = c->end->getSegment(start, false);
			if (co != nullptr) {
				co->editDist(-1);
			}
		}
	}
}


bool HHRoutePlanner::retrieveSegmentsGeometry(const SHARED_PTR<HHRoutingContext> & hctx, HHNetworkRouteRes * route,
											  bool routeSegments, SHARED_PTR<RouteCalculationProgress> progress) {
	if (progress != nullptr && progress->hhGetCalcCounter() > 0) {
		progress->hhIterationProgress((double) progress->hhGetCalcCounter() / maxCountReiteration);
	}
	bool costIncreased = false;
	bool countryCosts = hctx->rctx->config->router->countryTollRouter != nullptr;
	for (int i = 0; i < route->segments.size(); i++) {
		if (progress != nullptr && progress->hhGetCalcCounter() == 0) {
			progress->hhIterationProgress((double) i / route->segments.size());
		}
		HHNetworkSegmentRes & s = route->segments[i];
		if (s.segment == nullptr) {
			// start / end points
			if(i > 0 && i < route->segments.size() -1 ) {
				OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Error, "Segment ind %d is null.", i);
				return false;
			}
			continue;
		}
		
		if (routeSegments) {
			if (progress->isCancelled()) {
				return false;
			}
			auto cacheKey = std::make_pair(s.segment->start->index, s.segment->end->index);
			if (countryCosts) {
				auto cached = countryDetailedSegments.find(cacheKey);
				if (cached != countryDetailedSegments.end()) {
					s.list = cached->second.list;
					s.rtTimeDetailed = cached->second.rtTimeDetailed;
					continue;
				}
			}
			std::vector<SHARED_PTR<RouteSegment>> f = runDetailedRouting(hctx, s.segment->start, s.segment->end, true);
			if (progress->isCancelled()) {
				OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Warning, "runDetailedRouting() f.size()=%zu (cancel)", f.size());
				return false;
			}
			if (f.size() == 0) {
				bool full = hctx->config->FULL_DIJKSTRA_NETWORK_RECALC-- > 0;
				OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info,
								  "Route not found (%srecalc) %d -> %d",
								  full ? "dijkstra+" : "", (int)s.segment->start->index, (int)s.segment->end->index);
				if (full) {
					recalculateNetworkCluster(hctx, s.segment->start);
				}
				s.segment->editDist(-1);
				return true;
			}
			if (f.size() > 1) {
				OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Error, "More than one final route segment (hhRoutePlanner) [Native]");
				return false;
			}
			float distanceFromStart = f.at(0)->distanceFromStart;
			double maxIncCostCoefficient = incorrectCostAtStartEnd
				? hctx->config->MAX_INC_COST_CF_VIGILANT
				: hctx->config->MAX_INC_COST_CF;
			// Country toll costs are absent from the stored graph. Correct even modest increases,
			// not just the large discrepancies tolerated for ordinary map updates.
			if (countryCosts) {
				maxIncCostCoefficient = 1.01;
			}
			bool increased = (distanceFromStart + MAX_INC_COST_CORR)
				> (s.segment->dist + MAX_INC_COST_CORR) * maxIncCostCoefficient;
			// Keep country-aware details across retries; ordinary routes only convert an accepted edge.
			if (countryCosts || !increased) {
				s.rtTimeDetailed = distanceFromStart;
				s.list = convertFinalSegmentToResults(hctx->rctx, f.at(0));
			}
			if (countryCosts) {
				countryDetailedSegments.emplace(cacheKey, s);
			}
			if (increased) {
				if (DEBUG_VERBOSE_LEVEL > 0) {
					OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info,
									  "Route cost increased (%.2f > %.2f) between %d -> %d: recalculate route\n",
									  distanceFromStart, s.segment->dist, (int)s.segment->start->index, (int)s.segment->end->index);
				}
				s.segment->editDist(distanceFromStart);
				if (countryCosts) {
					hctx->loadNetworkSegmentPoint(s.segment->end, true);
					NetworkDBSegment * reverse = s.segment->end->getSegment(s.segment->start, false);
					if (reverse != nullptr) {
						reverse->editDist(distanceFromStart);
					}
				}
				// correct every underestimated shortcut of this route before recalculating it
				costIncreased = true;
				continue;
			}
		}
	}
	return costIncreased;
}

SHARED_PTR<RouteSegmentPoint> HHRoutePlanner::loadPoint(RoutingContext * ctx, const NetworkDBPoint * pnt) {
	std::vector<SHARED_PTR<RouteSegment>> segments = ctx->loadRouteSegment(pnt->startX, pnt->startY);
	SHARED_PTR<RouteSegment> seg = nullptr;
	for (auto & s : segments) {
		if (s) {
			seg = s;
			if (s->getRoad()->getId() == pnt->roadId && s->getSegmentStart() == pnt->start) {
				if (s->getSegmentEnd() != pnt->end) {
					seg = s->initRouteSegment(s, !s->isPositive());
				}
				break;
			}
		}
	}
	if (seg == nullptr || seg->getSegmentStart() != pnt->start || seg->getSegmentEnd() != pnt->end || seg->getRoad()->getId() != pnt->roadId) {
		// throw new IllegalStateException("Error on segment " + pnt.roadId / 64);
		return nullptr;
	}
	SHARED_PTR<RouteSegmentPoint> rsp = std::make_shared<RouteSegmentPoint>(seg->getRoad(), seg->getSegmentStart(), seg->getSegmentEnd(), 0);
	return rsp;
}

std::vector<SHARED_PTR<RouteSegment>> HHRoutePlanner::runDetailedRouting(const SHARED_PTR<HHRoutingContext> & hctx, const NetworkDBPoint * startS, const NetworkDBPoint * endS, bool useBoundaries) {
	std::vector<SHARED_PTR<RouteSegment>> f;
	hctx->rctx->config->planRoadDirection = 0; // A* bidirectional
	hctx->rctx->config->heurCoefficient = 1;
	// SPEEDUP: Speed up by just clearing visited
	hctx->rctx->unloadAllData(); // needed for proper multidijsktra work
	SHARED_PTR<RouteSegmentPoint> start = loadPoint(hctx->rctx, startS);
	SHARED_PTR<RouteSegmentPoint> end = loadPoint(hctx->rctx, endS);
	if (start == nullptr) {
		return f; // no logging it's same as end of previos segment
	} else if (end == nullptr) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info,
						  "End point is not present in detailed maps: Point %u (%u %d-%d)",
						  (unsigned int)endS->index, (unsigned int)(endS->roadId/64), (int)endS->start, (int)endS->end);
		return f;
	}
	double oldP = hctx->rctx->config->penaltyForReverseDirection;
	hctx->rctx->config->penaltyForReverseDirection *= 4;
	hctx->rctx->config->initialDirection = start->getRoad()->directionRoute(start->getSegmentStart(), start->isPositive());
	hctx->rctx->config->targetDirection = end->getRoad()->directionRoute(end->getSegmentEnd(), !end->isPositive());
	hctx->rctx->config->MAX_VISITED = useBoundaries ? -1 : MAX_POINTS_CLUSTER_ROUTING * 2;
	// boundaries help to reduce max visited (helpful for long ferries)
	if (useBoundaries) {
		int64_t ps = calcRPId(start, start->getSegmentEnd(), start->getSegmentStart());
		int64_t pe = calcRPId(end, end->getSegmentStart(), end->getSegmentEnd());
		std::vector<int64_t> excludedKeys = {ps, pe};
		f = searchRouteInternal(hctx->rctx, start, end, hctx->boundaries, excludedKeys);
	} else {
		f = searchRouteInternal(hctx->rctx, start, end, {}, {});
	}
	if (f.size() == 0) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info,
						  "No route found between %d %.5f %.5f Road (%d) name ('%s') -> %d %.5f %.5f Road (%d) name ('%s')",
						  (int) start->segmentStart, (float) get31LatitudeY(start->preciseY), (float) get31LongitudeX(start->preciseX),
						  (int) (start->getRoad()->getId() / 64), start->getRoad()->getName().c_str(),
						  (int) end->segmentStart, (float) get31LatitudeY(end->preciseY), (float) get31LongitudeX(end->preciseX),
						  (int) (end->getRoad()->getId() / 64), end->getRoad()->getName().c_str());
	}
	hctx->rctx->config->MAX_VISITED = -1;
	// clean up
	hctx->rctx->config->initialDirection = NO_DIRECTION;
	hctx->rctx->config->targetDirection = NO_DIRECTION;
	hctx->rctx->config->penaltyForReverseDirection = oldP;
	return f;
}

NetworkDBPoint * HHRoutePlanner::scanFinalPoint(NetworkDBPoint * finalPoint, std::vector<NetworkDBPoint *> & lt) {
	for (NetworkDBPoint * p : lt) {
		if (p->rt(true)->rtDistanceFromStart == 0 || p->rt(false)->rtDistanceFromStart == 0) {
			continue;
		}
		if (p->rt(true)->rtDistanceFromStart + p->rt(false)->rtDistanceFromStart <
			finalPoint->rt(true)->rtDistanceFromStart + finalPoint->rt(false)->rtDistanceFromStart) {
			finalPoint = p;
		}
	}
	return finalPoint;
}

double HHRoutePlanner::smallestSegmentCost(const SHARED_PTR<HHRoutingContext> & hctx, NetworkDBPoint * st, NetworkDBPoint * end) const {
	double dist = squareRootDist31(st->midX(), st->midY(), end->midX(), end->midY());
	return dist / hctx->rctx->config->router->getMaxSpeed();
}

bool HHRoutePlanner::touchesStartOrEnd(const NetworkDBPoint * point, const NetworkDBPoint * nextPoint, bool reverse) const {
	if (reverse) {
		return (point->rtRev != nullptr && point->rtRev->rtRouteToPoint == nullptr)
				|| (nextPoint->rtPos != nullptr && nextPoint->rtPos->rtRouteToPoint == nullptr);
	} else {
		return (point->rtPos != nullptr && point->rtPos->rtRouteToPoint == nullptr)
				|| (nextPoint->rtRev != nullptr && nextPoint->rtRev->rtRouteToPoint == nullptr);
	}
}

void HHRoutePlanner::addPointToQueue(const SHARED_PTR<HHRoutingContext> & hctx, SHARED_PTR<HH_QUEUE> queue, bool reverse,
									 NetworkDBPoint * point, NetworkDBPoint * parent, double segmentDist, double cost) {
	OsmAnd::ElapsedTimer timer;
	timer.Start();
	if (DEBUG_VERBOSE_LEVEL > 2) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info,
						  "Add  Point %u to visit - cost %.2f (%.2f prev, %.2f dist) > prev cost %.2f \n", (unsigned int)point->index,
						  cost, parent == nullptr ? 0 : parent->rt(reverse)->rtDistanceFromStart, segmentDist, point->rt(reverse)->rtCost);
	}
	if (point->rt(reverse)->rtVisited) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Error,
						  "Point %u (%u %d-%d) visited - cost %.2f > prev cost %.2f",
						  (unsigned int)point->index, (unsigned int)point->roadId / 64, point->start, point->end, cost, point->rt(reverse)->rtCost);
		return;
	}
	point->setCostParentRt(reverse, cost, parent, segmentDist);
	hctx->queueAdded.push_back(point);
	//OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Point added:%d %.2f %s", point->index, cost, reverse ? "rev" : "pos");
	queue->push(std::make_shared<NetworkDBPointCost>(point, cost, reverse)); // we need to add new object to not  remove / rebalance priority queue
	hctx->stats.addQueueTime += (double) timer.GetElapsedNanos() / 1000000;
	hctx->stats.addedVertices++;
	timer.Disable();
}

void HHRoutePlanner::addConnectedToQueue(const SHARED_PTR<HHRoutingContext> & hctx, SHARED_PTR<HH_QUEUE> & queue, NetworkDBPoint * point, bool reverse) {
	int depth = hctx->config->USE_MIDPOINT || hctx->config->MAX_DEPTH > 0 ? point->rt(reverse)->getDepth(reverse) : 0;
	if (hctx->config->MAX_DEPTH > 0 && depth >= hctx->config->MAX_DEPTH) {
		return;
	}
	OsmAnd::ElapsedTimer timer;
	timer.Start();
	int cnt = hctx->loadNetworkSegmentPoint(point, reverse);
	hctx->stats.loadEdgesCnt += cnt;
	hctx->stats.loadEdgesTime += (double) timer.GetElapsedNanos() / 1000000;
	for (NetworkDBSegment * connected : point->conn(reverse)) {
		NetworkDBPoint * nextPoint = reverse ? connected->start : connected->end;
		if (!hctx->config->USE_CH && !hctx->config->USE_CH_SHORTCUTS && connected->shortcut) {
			continue;
		}
		if (nextPoint->rtExclude) {
			continue;
		}
		// modify CH to not compute all top points
		if (hctx->config->USE_CH && (nextPoint->chInd() > 0 && nextPoint->chInd() < point->chInd())) {
			continue;
		}
		if (hctx->config->USE_MIDPOINT && std::min(depth, hctx->config->MIDPOINT_MAX_DEPTH) > nextPoint->midPntDepth() + hctx->config->MIDPOINT_ERROR) {
			continue;
		}
		if (connected->dist < 0) {
			// disabled segment
			continue;
		}
		if (ASSERT_AND_CORRECT_DIST_SMALLER && hctx->config->HEURISTIC_COEFFICIENT > 0
			&& smallestSegmentCost(hctx, point, nextPoint) - connected->dist >  1) {
			if (touchesStartOrEnd(point, nextPoint, reverse)) {
				incorrectCostAtStartEnd = true;
			}
			double sSegmentCost = smallestSegmentCost(hctx, point, nextPoint);
			OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info,
							  "Incorrect distance Point %u -> Point %u: db = %.2f > fastest %.2f",
							  (unsigned int)point->index, (unsigned int)nextPoint->index, connected->dist, sSegmentCost);
			connected->editDist(sSegmentCost);
		}
		double cost = point->rt(reverse)->rtDistanceFromStart  + connected->dist + hctx->distanceToEnd(reverse, nextPoint);
		if (ASSERT_COST_INCREASING && point->rt(reverse)->rtCost - cost > 1) {
			OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Error,
							  "Point %u (%u %d-%d) (cost %.2f) -> %u (cost %.2f) st=%.2f-> + %.2f, toend=%.2f->%.2f: ",
							  (unsigned int)point->index, (unsigned int)point->roadId / 64, point->start, point->end, point->rt(reverse)->rtCost,
							  (unsigned int)nextPoint->index, cost, point->rt(reverse)->rtDistanceFromStart, connected->dist,
							  point->rt(reverse)->rtDistanceToEnd, hctx->distanceToEnd(reverse, nextPoint));
			return;
		}
		double exCost = nextPoint->rt(reverse)->rtCost;
		if ((exCost == 0 && !nextPoint->rt(reverse)->rtVisited) || cost < exCost) {
			addPointToQueue(hctx, queue, reverse, nextPoint, point, connected->dist, cost);
		}
	}
	hctx->unloadExpandedSegments(point);
}

NetworkDBPoint * HHRoutePlanner::runRoutingPointsToPoints(const SHARED_PTR<HHRoutingContext> & hctx,
														  UNORDERED_map<int64_t, NetworkDBPoint *> & stPoints,
														  UNORDERED_map<int64_t, NetworkDBPoint *> & endPoints) {
	UNORDERED_map<int64_t, NetworkDBPoint *>::iterator it;
	for (it = stPoints.begin(); it != stPoints.end(); it++) {
		NetworkDBPoint * start = it->second;
		if (start->rtExclude) {
			continue;
		}
		double cost = start->rt(false)->rtCost;
		addPointToQueue(hctx, hctx->queue(false), false, start, nullptr, start->rt(false)->rtDistanceFromStart,
						cost <= 0 ? MINIMAL_COST : cost);
	}
	for (it = endPoints.begin(); it != endPoints.end(); it++) {
		NetworkDBPoint * end = it->second;
		if (end->rtExclude) {
			continue;
		}
		double cost = end->rt(true)->rtCost;
		addPointToQueue(hctx, hctx->queue(true), true, end, nullptr, end->rt(true)->rtDistanceFromStart,
						cost <= 0 ? MINIMAL_COST : cost);
	}
	NetworkDBPoint * t = runRoutingWithInitQueue(hctx);
	return t;
}

NetworkDBPoint * HHRoutePlanner::runRoutingWithInitQueue(const SHARED_PTR<HHRoutingContext> & hctx) {
	float DIR_CONFIG = hctx->config->DIJKSTRA_DIRECTION;
	SHARED_PTR<RouteCalculationProgress> progress = hctx->rctx == nullptr ? nullptr : hctx->rctx->progress;
	double straightStartEndCost = squareRootDist31(hctx->startX, hctx->startY, hctx->endX, hctx->endY) /
			hctx->rctx->config->router->getMaxSpeed();
	if (progress != nullptr && progress->hhGetCalcCounter() > 0) {
		progress->hhIterationProgress((double) progress->hhGetCalcCounter() / maxCountReiteration);
	}
	while (true) {
		SHARED_PTR<HH_QUEUE> queue;
		if (hctx->USE_GLOBAL_QUEUE) {
			queue = hctx->queue(false);
			if (queue->empty()) {
				break;
			}
		} else {
			SHARED_PTR<HH_QUEUE> pos = hctx->queue(false);
			SHARED_PTR<HH_QUEUE> rev = hctx->queue(true);
			if (hctx->config->DIJKSTRA_DIRECTION == 0 || (!rev->empty() && !pos->empty())) {
				if (rev->empty() || pos->empty()) {
					break;
				}
				queue = pos->top()->cost < rev->top()->cost ? pos : rev;
			} else {
				queue = hctx->config->DIJKSTRA_DIRECTION > 0 ? pos : rev;
				if (queue->empty()) {
					break;
				}
			}
		}
		if (progress != nullptr && progress->isCancelled()) {
			return nullptr;
		}
		OsmAnd::ElapsedTimer timer;
		timer.Start();
		SHARED_PTR<NetworkDBPointCost> pointCost = queue->top();
		queue->pop();
		NetworkDBPoint * point = pointCost->point;
		bool rev = pointCost->rev;
		hctx->stats.pollQueueTime += (double) timer.GetElapsedNanos() / 1000000;
		hctx->stats.visitedVertices++;
		if (point->rt(!rev)->rtVisited) {
			if (hctx->stats.firstRouteVisitedVertices == 0) {
				hctx->stats.firstRouteVisitedVertices = hctx->stats.visitedVertices;
				if (DIR_CONFIG == 0 && hctx->config->HEURISTIC_COEFFICIENT != 0) {
					// focus on 1 direction as it slightly faster
					DIR_CONFIG = rev ? -1 : 1;
				}
			}
			if (hctx->config->HEURISTIC_COEFFICIENT == 0 && hctx->config->DIJKSTRA_DIRECTION == 0) {
				// Valid only HC=0, Dijkstra as we run Many-to-Many - Test( Lat 49.12691 Lon 9.213685 -> Lat 49.155483 Lon 9.2140045)
				NetworkDBPoint * finalPoint = point;
				finalPoint = scanFinalPoint(finalPoint, hctx->visited);
				finalPoint = scanFinalPoint(finalPoint, hctx->visitedRev);
				return finalPoint;
			} else {
				double rcost = point->rt(true)->rtDistanceFromStart + point->rt(false)->rtDistanceFromStart;
				if (rcost <= pointCost->cost) {
					// Universal condition to stop: works for any algorithm - cost equals to route length
					return point;
				} else {
					queue->push(std::make_shared<NetworkDBPointCost>(point, rcost, rev));
					point->markVisited(rev);
					continue;
				}
			}
		}
		if (point->rt(rev)->rtVisited) {
			continue;
		}
		hctx->stats.uniqueVisitedVertices++;
		point->markVisited(rev);
		hctx->visited.push_back(point);
		(rev ? hctx->visited : hctx->visitedRev).push_back(point);
		printPoint(point, rev);
		if (progress != nullptr && straightStartEndCost > 0 && progress->hhGetCalcCounter() == 0) {
			const double STRAIGHT_TO_ROUTE_COST = 1.25; // approximate, tested on car/bike
			// correlation between straight-cost and route-cost (enough for the progress bar)
			double k = (pointCost->cost - straightStartEndCost) / straightStartEndCost * STRAIGHT_TO_ROUTE_COST;
			progress->hhIterationProgress(k);
		}
		if (hctx->config->MAX_COST > 0 && pointCost->cost > hctx->config->MAX_COST) {
			break;
		}
		if (hctx->config->MAX_SETTLE_POINTS > 0 && (rev ? hctx->visitedRev : hctx->visited).size() > hctx->config->MAX_SETTLE_POINTS) {
			break;
		}
		
		bool directionAllowed = (DIR_CONFIG <= 0 && rev) || (DIR_CONFIG >= 0 && !rev);
		if (directionAllowed) {
			addConnectedToQueue(hctx, queue, point, rev);
		}
	}
	return nullptr;
}

void HHRoutePlanner::printPoint(NetworkDBPoint * p, bool rev) const {
	if (DEBUG_VERBOSE_LEVEL > 1) {
		int64_t pind = 0;
		int64_t pchInd = 0;
		if (p->rt(rev)->rtRouteToPoint != nullptr) {
			pind = p->rt(rev)->rtRouteToPoint->index;
			pchInd = p->rt(rev)->rtRouteToPoint->chInd();
		}
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Visit Point %s %u [%d] (from %u [%u]) (cost %.1f s) %.5f/%.5f - %u",
						  rev ? "<-" : "->", (unsigned int)p->index, p->chInd(), (unsigned int)pind, (unsigned int)pchInd, p->rt(rev)->rtCost,
						  get31LatitudeY(p->startY), get31LongitudeX(p->startX), (unsigned int)p->roadId / 64);
	}
}

void HHRoutePlanner::calcAlternativeRoute(const SHARED_PTR<HHRoutingContext> & hctx, HHNetworkRouteRes * route,
										  UNORDERED_map<int64_t, NetworkDBPoint *> & stPoints, UNORDERED_map<int64_t,
										  NetworkDBPoint *> & endPoints, SHARED_PTR<RouteCalculationProgress> & progress) {
	std::vector<NetworkDBPoint *> exclude;
	HHNetworkRouteRes * rt = route;
	// distances between all points and start/end
	std::vector<NetworkDBPoint *> points;
	for (int i = 0; i < route->segments.size(); i++) {
		NetworkDBSegment * s = route->segments.at(i).segment;
		if (s == nullptr) {
			continue;
		}
		if(points.size() == 0) {
			points.push_back(s->start);
		}
		points.push_back(s->end);
	}
	double * distances = new double[points.size()];
	NetworkDBPoint * prev = nullptr;
	for (int i = 0; i < sizeof(distances); i++) {
		NetworkDBPoint * pnt = points.at(i);
		if (i == 0) {
			distances[i] = squareRootDist31(hctx->startX, hctx->startY, pnt->midX(), pnt->midY());
		} else if (i == sizeof(distances) - 1) {
			distances[i] = squareRootDist31(hctx->endX, hctx->endY, pnt->midX(), pnt->midY());
		} else {
			distances[i] = squareRootDist31(prev->midX(), prev->midY(), pnt->midX(), pnt->midY());
		}
		prev = pnt;
	}
	
	// calculate min(cumPos, cumNeg) distance
	double * cdistPos = new double[sizeof(distances)];
	double * cdistNeg = new double[sizeof(distances)];
	for (int i = 0; i < sizeof(distances); i++) {
		if(i == 0) {
			cdistPos[0] = distances[i];
			cdistNeg[sizeof(distances) - 1] = distances[sizeof(distances)- 1];
		} else {
			cdistPos[i] = cdistPos[i - 1] + distances[i];
			cdistNeg[sizeof(distances) - i - 1] = cdistNeg[sizeof(distances) - i] + distances[sizeof(distances) - i - 1];
		}
	}
	double * minDistance = new double[sizeof(distances)];
	bool * useToSkip = new bool[sizeof(distances)];
	int altPoints = 0;
	for (int i = 0; i < sizeof(distances); i++) {
		minDistance[i] = std::min(cdistNeg[i], cdistPos[i]) * hctx->config->ALT_EXCLUDE_RAD_MULT;
		bool coveredByPrevious = false;
		for (int j = 0; j < i; j++) {
			if (useToSkip[j] && cdistPos[i] - cdistPos[j] < minDistance[j] * hctx->config->ALT_EXCLUDE_RAD_MULT_IN) {
				coveredByPrevious = true;
				break;
			}
		}
		if(!coveredByPrevious) {
			useToSkip[i] = true;
			altPoints ++;
		} else {
			minDistance[i] = 0; // for printing purpose
		}
	}
	if (DEBUG_VERBOSE_LEVEL >= 1) {
		std::string s = "[";
		for (int i = 0; i < sizeof(minDistance); i++) {
			if (i > 0) {
				s += ", ";
			}
			s += to_string(minDistance[i]);
		}
		s += "]";
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Selected %d points for alternatives %s\n", altPoints, s.c_str());
	}
	if (progress->isCancelled()) {
		return;
	}
	for (int i = 0; i < sizeof(distances); i++) {
		if (!useToSkip[i]) {
			continue;
		}
		hctx->clearVisited(stPoints, endPoints);
		for (NetworkDBPoint * pnt : exclude) {
			pnt->rtExclude = false;
		}
		exclude.clear();
		
		LatLon pnt = points.at(i)->getPoint();
		//std::vector<NetworkDBPoint *> getClosestObjects(double latitude, double longitude, double radius);
		std::vector<NetworkDBPoint *> objs = hctx->pointsRect.getClosestObjects(pnt.lat, pnt.lon, minDistance[i]);
		for (NetworkDBPoint * p : objs) {
			LatLon pCoords = p->getPoint();
			if (getDistance(pCoords.lat, pCoords.lon, pnt.lat, pnt.lon) <= minDistance[i]) {
				exclude.push_back(p);
				p->rtExclude = true;
			}
		}
		
		NetworkDBPoint * finalPnt = runRoutingPointsToPoints(hctx, stPoints, endPoints);
		if (progress->isCancelled()) {
			return;
		}
		if (finalPnt != nullptr) {
			double cost = (finalPnt->rt(false)->rtDistanceFromStart + finalPnt->rt(true)->rtDistanceFromStart);
			if (DEBUG_VERBOSE_LEVEL == 1) {
				OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "Alternative route cost: %.2f", cost);
			}
			rt = createRouteSegmentFromFinalPoint(hctx, finalPnt);
			route->altRoutes.push_back(rt);
		} else {
			break;
		}
	}
	
	std::sort(route->altRoutes.begin(), route->altRoutes.end(), [](HHNetworkRouteRes * o1, HHNetworkRouteRes * o2) {
		return o1->getHHRoutingTime() > o2->getHHRoutingTime();
	});
	
	int size = (int) route->altRoutes.size();
	if (size > 0) {
		for(int k = 0; k < route->altRoutes.size(); ) {
			HHNetworkRouteRes * altR = route->altRoutes.at(k);
			bool unique = true;
			for (int j = 0; j <= k; j++) {
				HHNetworkRouteRes * cmp = j == k ? route : route->altRoutes.at(j);
				std::set<int64_t> cp = altR->uniquePoints;
				retainAll(cp, cmp->uniquePoints);                
				if (cp.size() >= hctx->config->ALT_NON_UNIQUENESS * altR->uniquePoints.size()) {
					unique = false;
					break;
				}
			}
			if (unique) {
				k++;
			} else {
				route->altRoutes.erase(route->altRoutes.begin() + k);
			}
		}
		if (route->altRoutes.size() > 0 && hctx->config->STATS_VERBOSE_LEVEL > 0) {
			OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info,
							  "Cost %.2f - %.2f [%zu unique / %d]...",
							  route->altRoutes.at(0)->getHHRoutingTime(),
							  route->altRoutes.at(route->altRoutes.size() - 1)->getHHRoutingTime(),
							  route->altRoutes.size(), size);
		}
		int ind = DEBUG_ALT_ROUTE_SELECTION % (route->altRoutes.size() + 1);
		if (ind > 0) {
			HHNetworkRouteRes * rts = route->altRoutes.at(ind - 1);
			if (hctx->config->STATS_VERBOSE_LEVEL > 0) {
				OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "%d select %.2f ", DEBUG_ALT_ROUTE_SELECTION, rts->getHHRoutingTime());
			}
			route->detailed = rts->detailed;
			route->segments = rts->segments;
			std::vector<HHNetworkRouteRes *> r;
			r.push_back(rts);
			route->altRoutes = r;
		}
	}
	
	for (NetworkDBPoint * pnt : exclude) {
		pnt->rtExclude = false;
	}
}

bool HHRoutePlanner::retainAll(std::set<int64_t> & source, const std::set<int64_t> & other) const {
	if (source == other) {
		return false;
	} else {
		bool modified = false;
		std::set<int64_t>::iterator iter = source.begin();
		while (iter != source.end()) {
			int64_t value = *iter;
			auto it = other.find(value);
			if (it == other.end()) {
				source.erase(iter);
				modified = true;
			}
			iter++;
		}
		return modified;
	}
}

void HHRoutePlanner::filterPointsBasedOnConfiguration(const SHARED_PTR<HHRoutingContext> & hctx) {
	SHARED_PTR<GeneralRouter>  & vr = hctx->rctx->config->router;
	UNORDERED_map<string, string> tm;
	if (vr->hhNativeFilter.size() > 0) {
		tm = vr->hhNativeFilter;
	} else {
		UNORDERED_map<string, RoutingParameter> & parameters = vr->getParameters();
		for (const auto & es : vr->getParameterValues()) {
			string paramId = es.first;
			// These parameters don't affect the routing filters
			// This assumption probably shouldn't be used in general and only for popular parameters)
			if (parameters.find(paramId) != parameters.end() && paramId != GeneralRouterConstants::USE_SHORTEST_WAY
				&& paramId != GeneralRouterConstants::USE_HEIGHT_OBSTACLES
				&& !startsWith(paramId, GeneralRouterConstants::GROUP_RELIEF_SMOOTHNESS_FACTOR)) {
				tm.insert(std::make_pair(paramId, es.second));
			}
		}
	}
	if (hctx->filterRoutingParameters.size() == tm.size()) {
		bool eq = true;
		for (const auto & t : tm) {
			if (hctx->filterRoutingParameters.find(t.first) == hctx->filterRoutingParameters.end()) {
				eq = false;
				break;
			}
		}
		if (eq) {
			return;
		}
	}
	for (auto & it : hctx->pointsById) {
		it.second->rtExclude = false;
	}
	if (tm.size() == 0) {
		// no parameters
		hctx->filterRoutingParameters = tm;
		return;
	}
	if (hctx->config->STATS_VERBOSE_LEVEL > 0) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, " Filter points based on parameters...");
	}
	OsmAnd::ElapsedTimer timer;
	timer.Start();
	const SHARED_PTR<RoutingIndex> regR = std::make_shared<RoutingIndex>();
	SHARED_PTR<RouteDataObject> rdo = std::make_shared<RouteDataObject>(regR);
	for (auto & it : hctx->pointsById) {
		NetworkDBPoint * pnt = it.second;
		for (TagValuePair & tp : pnt->tagValues) {
			tp.additionalAttribute = -1;
		}
	}
	int filtered = 0;
	for (auto & it : hctx->pointsById) {
		NetworkDBPoint * pnt = it.second;
		if (pnt->tagValues.size() > 0) {
			rdo->types.clear();
			for (TagValuePair & tp : pnt->tagValues) {
				// reuse additionalAttribute to cache values
				if (tp.additionalAttribute < 0) {
					tp.additionalAttribute = regR->searchRouteEncodingRule(tp.tag, tp.value);
				}
				if (tp.additionalAttribute < 0) {
					tp.additionalAttribute = (int32_t)regR->routeEncodingRules.size();
					regR->initRouteEncodingRule(tp.additionalAttribute, tp.tag, tp.value);
				}
				rdo->types.push_back(tp.additionalAttribute);
			}
			pnt->rtExclude = !currentCtx->rctx->config->router->acceptLine(rdo);
			// This might speed up for certain avoid parameters 
			// but produces unpredictably wrong results (prefer_unpaved) when shortcuts are calculated - error 300%
			// if (!pnt->rtExclude) {
			//	// constant should be reduced if route is not found
			// 	pnt->rtExclude = currentCtx->rctx->config->router->defineSpeedPriority(rdo, pnt->end > pnt->start) < EXCLUDE_PRIORITY_CONSTANT;
			// }
			if (pnt->rtExclude) {
				filtered++;
			}
			pnt->tagValues = {};
		}
	}
	hctx->filterRoutingParameters = tm;
	double time = timer.GetElapsedMs();
	hctx->stats.loadPointsTime += time;
	if (hctx->config->STATS_VERBOSE_LEVEL > 0) {
		OsmAnd::LogPrintf(OsmAnd::LogSeverityLevel::Info, "%d excluded from %zu, %.f ms\n", filtered, hctx->pointsById.size(), time);
	}
}

#endif /*_OSMAND_HH_ROUTE_PLANNER_CPP*/
