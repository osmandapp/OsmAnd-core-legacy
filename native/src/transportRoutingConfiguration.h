#ifndef _OSMAND_TRANSPORT_ROUTING_CONFIGURATION_H
#define _OSMAND_TRANSPORT_ROUTING_CONFIGURATION_H
#include "CommonCollections.h"
#include "boost/dynamic_bitset.hpp"
#include "commonOsmAndCore.h"
// #include <algorithm>

class GeneralRouter;
typedef boost::dynamic_bitset<> dynbitset;

struct TransportRoutingConfiguration {
	const string KEY = "public_transport";
	int32_t zoomToLoadTiles = 15;
	int32_t walkRadius = 1500;
	int32_t walkChangeRadius = 300;
	int32_t maxNumberOfChanges = 2; // replaced with max_num_changes

	int32_t ptLimitResultsByNumber = 50; // pt_limit - limit number of best routes (0 = unlimited)

	double increaseForAlternativesRoutes = 2.0;
	double increaseForAltRoutesWalking = 3.0;

	int combineAltRoutesDiffStops = 120;
	int combineAltRoutesSumDiffStops = 300;

	int32_t maxRouteTime = 60 * 60 * 10;
	int32_t maxRouteDistance = 0;
	int32_t maxRouteIncreaseSpeed = 30;
	SHARED_PTR<GeneralRouter> router;

	float walkSpeed = (float)(3.6 / 3.6);
	float defaultTravelSpeed = (60 / 3.6);

	int32_t defaultStopTime = 0;
	UNORDERED(map)<string, int32_t> stopTimes;

	int32_t defaultBoardingTime = 0;
	UNORDERED(map)<string, int32_t> boardingTimes;

	int32_t defaultChangeTime = 0;
	UNORDERED(map)<string, int32_t> changingTimes;

	// Departure time in ms since epoch. When set (> 0), a route with opening_hours=* is not boarded at a time
	// when it does not run (e.g. night buses during the day). 0 - opening_hours are ignored.
	int64_t departureTime = 0;

	// Lines of these operators are never boarded (OsmAnd#27090). NO_OPERATOR stands for lines without operator tag.
	const string NO_OPERATOR = "-";
	UNORDERED(set)<string> avoidOperators;

	bool useSchedule = false;

	int32_t scheduleTimeOfDay = 12 * 60 * 6;
	int32_t scheduleMaxTime = 50 * 6;
	//    int32_t scheduleDayNumber; Unused
	MAP_STR_FLOAT speed;
	UNORDERED(map)<string, float> rawTypes;

	TransportRoutingConfiguration();

	TransportRoutingConfiguration(SHARED_PTR<GeneralRouter> prouter,
								  MAP_STR_STR params);

	void addAvoidOperator(const std::string &operatorName);
	bool hasAvoidOperators() const;
	bool isAvoidedOperator(const std::string &operatorName) const;

	float getSpeedByRouteType(std::string routeType);
	dynbitset getRawBitset(std::string tg, std::string vl);
	uint getRawType(string &tg, string &vl);

	int32_t getStopTime(const std::string &routeType);
	int32_t getBoardingTime(const std::string &routeType);
	int32_t getChangeTime(const std::string &fromRouteType, const std::string &toRouteType);
};

#endif	//_OSMAND_TRANSPORT_ROUTING_CONFIGURATION_H
