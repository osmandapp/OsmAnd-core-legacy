#ifndef _OSMAND_ROUNDABOUT_TURN_CPP
#define _OSMAND_ROUNDABOUT_TURN_CPP

#include "roundaboutTurn.h"
#include "commonOsmAndCore.h"
#include "routeSegmentResult.h"
#include "roadSplitStructure.h"

RoundaboutTurn::RoundaboutTurn(vector<SHARED_PTR<RouteSegmentResult>>& routeSegmentResults, int i, bool leftSide)
    : routeSegmentResults(routeSegmentResults)
    , iteration(i)
    , leftSide(leftSide)
{
    current = routeSegmentResults.size() > i ? routeSegmentResults[i] : nullptr;
    prev = i > 0 && routeSegmentResults.size() > i ? routeSegmentResults[i - 1] : nullptr;
    roundabout = current && current->object->roundabout();
    prevRoundabout = prev && prev->object->roundabout();
    miniRoundabout = isMiniRoundabout(prev, current);
}

bool RoundaboutTurn::isRoundaboutExist() {
    return roundabout || miniRoundabout || prevRoundabout;
}

SHARED_PTR<TurnType> RoundaboutTurn::getRoundaboutType() {
    if (!prev || !current) {
        return nullptr;
    }
    if (prevRoundabout) {
        // already analyzed!
        return nullptr;
    }
    if (roundabout) {
        return processRoundaboutTurn();
    }
    if (miniRoundabout) {
        return processMiniRoundaboutTurn();
    }
    return nullptr;
}

bool RoundaboutTurn::isMiniRoundabout(SHARED_PTR<RouteSegmentResult> prev, SHARED_PTR<RouteSegmentResult> current) {
    if (!prev || !current) {
        return false;
    }
    
    std::vector<uint32_t> prevTypes = prev->object->getPointTypes(prev->getEndPointIndex());
    std::vector<uint32_t> currentTypes = current->object->getPointTypes(current->getStartPointIndex());
    uint32_t miniType = prev->object->region->searchRouteEncodingRule("highway", "mini_roundabout");
    if (miniType == -1) {
        return false;
    }
    bool p = false;
    bool c = false;
    for (int t : prevTypes) {
        if (t == miniType) {
            p = true;
            break;
        }
    }
    for (int t : currentTypes) {
        if (t == miniType) {
            c = true;
            break;
        }
    }
    return p && c;
}

SHARED_PTR<TurnType> RoundaboutTurn::processRoundaboutTurn() {
    int exit = 1;
    auto last = current;
    auto firstRoundabout = current;
    auto lastRoundabout = current;
    bool clockwise = isClockwise(leftSide);
    bool exitInside = isExitInside(clockwise);
    for (int j = iteration; j < routeSegmentResults.size(); j++) {
        auto rnext = routeSegmentResults[j];
        last = rnext;
        if (rnext->object->roundabout()) {
            lastRoundabout = rnext;
            bool plus = rnext->getStartPointIndex() < rnext->getEndPointIndex();
            int k = rnext->getStartPointIndex();
            if (j == iteration) {
                // first exit could be immediately after roundabout enter
                //                    k = plus ? k + 1 : k - 1;
            }
            while (k != rnext->getEndPointIndex()) {
                int attachedRoads = countExits(rnext, k, clockwise, exitInside);
                if (attachedRoads > 0) {
                    exit++;
                }
                k = plus ? k + 1 : k - 1;
            }
        } else {
            break;
        }
    }
    // combine all roundabouts
    auto t = TurnType::getPtrExitTurn(exit, 0, clockwise);
    float turnAngle = calculateRoundaboutTurnAngle(last, firstRoundabout, lastRoundabout, -1);
    t->setTurnAngle(turnAngle);
    return t;
}

// least total turn (degrees) along the passed roundabout part to trust its direction
static const double MIN_ROUNDABOUT_TURN_SUM = 30;

// Direction the route goes round, taken from the geometry of the roundabout ways it passes:
// junction=circular may be two-way (#13497), so the driving side alone is not enough.
// When the passed part turns too little to tell, returns defaultValue, inverted against the oneway.
bool RoundaboutTurn::isClockwise(bool defaultValue) {
    double turnSum = 0;
    int64_t px = 0, py = 0;
    double pdx = 0, pdy = 0;
    bool hasPoint = false, hasDirection = false;
    for (int j = iteration; j < routeSegmentResults.size(); j++) {
        const auto& s = routeSegmentResults[j];
        if (!s->object->roundabout()) {
            break;
        }
        bool plus = s->getStartPointIndex() < s->getEndPointIndex();
        for (int k = s->getStartPointIndex(); ; k = plus ? k + 1 : k - 1) {
            int64_t x = s->object->pointsX[k];
            int64_t y = s->object->pointsY[k];
            if (hasPoint && (x != px || y != py)) {
                double dx = (double)(x - px), dy = (double)(y - py);
                if (hasDirection) {
                    turnSum += atan2(pdx * dy - pdy * dx, pdx * dx + pdy * dy) * 180 / M_PI;
                }
                pdx = dx;
                pdy = dy;
                hasDirection = true;
            }
            px = x;
            py = y;
            hasPoint = true;
            if (k == s->getEndPointIndex()) {
                break;
            }
        }
    }
    if (std::abs(turnSum) < MIN_ROUNDABOUT_TURN_SUM) {
        int oneway = current->object->getOneway();
        bool plus = current->getStartPointIndex() < current->getEndPointIndex();
        return oneway != 0 && (oneway > 0) != plus ? !defaultValue : defaultValue;
    }
    // y31 grows to the south, so a positive turn is clockwise on the map
    return turnSum > 0;
}

bool RoundaboutTurn::isExitInside(bool clockwise) {
    for (int j = iteration + 1; j < routeSegmentResults.size(); j++) {
        const auto& s = routeSegmentResults[j];
        if (!s->object->roundabout()) {
            const auto& ring = routeSegmentResults[j - 1];
            return isInside(ring, ring->getEndPointIndex(), s, clockwise);
        }
    }
    return false;
}

int RoundaboutTurn::countExits(const SHARED_PTR<RouteSegmentResult>& ring, int point, bool clockwise, bool countInside) {
    int count = 0;
    for (const auto& attached : ring->getAttachedRoutes(point)) {
        if (countInside || !isInside(ring, point, attached, clockwise)) {
            count++;
        }
    }
    return count;
}

bool RoundaboutTurn::isInside(const SHARED_PTR<RouteSegmentResult>& ring, int point,
                              const SHARED_PTR<RouteSegmentResult>& road, bool clockwise) {
    bool plus = ring->getStartPointIndex() < ring->getEndPointIndex();
    int size = (int) ring->object->pointsX.size();
    int first = plus ? 0 : size - 1;
    int last = plus ? size - 1 : 0;
    float from = point == first ? ring->getBearingBegin(point, 1) : ring->getBearingEnd(point, 1);
    float to = point == last ? ring->getBearingEnd(point, 1) : ring->getBearingBegin(point, 1);
    float backAngle = (float) normalizeDegrees360(from + 180 - to);
    float roadAngle = (float) normalizeDegrees360(road->getBearingBegin() - to);
    return clockwise ? roadAngle < backAngle : roadAngle > backAngle;
}

float RoundaboutTurn::calculateRoundaboutTurnAngle(const SHARED_PTR<RouteSegmentResult>& last,
                                                   const SHARED_PTR<RouteSegmentResult>& firstRoundabout,
                                                   const SHARED_PTR<RouteSegmentResult>& lastRoundabout, int ind) {
    float turnAngle;
    // usually covers more than expected
    float turnAngleBasedOnOutRoads = (float) degreesDiff(
            ind < 0 ? last->getBearingBegin() : last->getBearingBegin(ind, DIST_BEARING_DETECT), prev->getBearingEnd());
    // Angle based on circle method tries
    // 1. to calculate antinormal to roundabout circle on roundabout entrance and
    // 2. normal to roundabout circle on roundabout exit
    // 3. calculate angle difference
    // This method doesn't work if you go from S to N touching only 1 point of roundabout,
    // but it is very important to identify very sharp or very large angle to understand did you pass whole roundabout or small entrance
    float turnAngleBasedOnCircle = (float) -degreesDiff(firstRoundabout->getBearingBegin(),
            ind < 0 ? last->getBearingEnd() : lastRoundabout->getBearingEnd(ind, DIST_BEARING_DETECT) + 180);
    if (abs(turnAngleBasedOnOutRoads) > 120) {
        // correctly identify if angle is +- 180, so we approach from left or right side
        turnAngle = turnAngleBasedOnCircle;
    } else {
        turnAngle = turnAngleBasedOnOutRoads;
    }
    return turnAngle;
}

SHARED_PTR<TurnType> RoundaboutTurn::processMiniRoundaboutTurn() {
    const auto & attachedRoutes = current->getAttachedRoutes(current->getStartPointIndex());
    bool clockwise = current->object->isClockwise(leftSide);
    if (attachedRoutes.size() > 0) {
        SHARED_PTR<RoadSplitStructure> rs = calculateSimpleRoadSplitStructure(attachedRoutes);
        int rightAttaches = rs->roadsOnRight;
        int leftAttaches = rs->roadsOnLeft;
        int exit = 1;
        if (clockwise) {
            exit += leftAttaches;
        } else {
            exit += rightAttaches;
        }
        SHARED_PTR<TurnType> t = std::make_shared<TurnType>(TurnType::getExitTurn(exit, 0, leftSide));
        float turnAngleBasedOnOutRoads = (float) degreesDiff(current->getBearingBegin(), prev->getBearingEnd());
        float turnAngleBasedOnCircle = (float) degreesDiff(current->getBearingBegin(), prev->getBearingEnd() + 180);
        if (abs(turnAngleBasedOnOutRoads) > 120) {
            t->setTurnAngle(turnAngleBasedOnCircle) ;
        } else {
            t->setTurnAngle(turnAngleBasedOnOutRoads) ;
        }
        return t;
    }
    return nullptr;
}

SHARED_PTR<RoadSplitStructure> RoundaboutTurn::calculateSimpleRoadSplitStructure(const vector<SHARED_PTR<RouteSegmentResult>>& attachedRoutes) {
    double prevAngle = normalizeDegrees360(prev->getBearingBegin() - 180);
    double currentAngle = normalizeDegrees360(current->getBearingBegin());
    SHARED_PTR<RoadSplitStructure> rs = std::make_shared<RoadSplitStructure>();
    for (const auto & attached : attachedRoutes) {
        double attachedAngle = normalizeDegrees360(attached->getBearingBegin());
        bool rightSide;
        if (prevAngle > currentAngle) {
            rightSide = attachedAngle > currentAngle && attachedAngle < prevAngle;
        } else {
            bool leftSide = attachedAngle > prevAngle && attachedAngle < currentAngle;
            rightSide = !leftSide;
        }
        
        if (rightSide) {
            rs->roadsOnRight++;
        } else {
            rs->roadsOnLeft++;
        }
    }
    return rs;
}

#endif /*_OSMAND_ROUNDABOUT_TURN_H*/
