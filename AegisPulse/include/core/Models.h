#ifndef MODELS_H
#define MODELS_H

#include <string>
#include <vector>

struct MapNode {
    int id;
    double lat;
    double lng;
    std::string type;      // "HOSPITAL" or "INTERSECTION"
    std::string name;
    bool isBlocked;
};

struct RoadEdge {
    int toNodeId;
    double baseDistance;      // Exact length in meters (computed via Haversine)
    double trafficMultiplier; // 1.0 = free flow, 1.5+ = Karachi traffic
    bool isBlocked;           // true = monsoon flooding / blockade
};

struct ResponderUnit {
    int id;
    std::string callsign;
    std::string mode;         // "GROUND" or "AIR"
    double lat;
    double lng;
    double speedMps;
    std::string status;       // "IDLE" or "DISPATCHED"
    int targetHospitalId = -1;
    std::vector<int> assignedRoute;
    int currentWaypointIdx = 0;
};

#endif
