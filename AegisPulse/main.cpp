#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <unordered_map>
#include <cmath>
#include "include/core/Models.h"
#include "include/core/GeoMath.h"
#include "include/core/CityGraph.h"
#include "include/spatial/Quadtree.h"
#include "include/net/MiniServer.h"

std::string readFile(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open()) return "";
    std::ostringstream ss;
    ss << file.rdbuf();
    return ss.str();
} 

std::string escapeJson(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else out += c;
    }
    return out;
}

int main() {
    // 1. Initialize Karachi Road Graph (Adjacency List)
    CityGraph karachiGraph;
    karachiGraph.seedKarachiNetwork();

    // 2. Initialize Live Fleet Registry (Hash Table)
    std::unordered_map<int, ResponderUnit> unitRegistry;
    unitRegistry[1] = {1, "AMB-01 (Saddar)",    "GROUND", 24.8555, 67.0265, 18.0, "IDLE", -1, {}, 0};
    unitRegistry[2] = {2, "EDHI-02 (Gulshan)",  "GROUND", 24.9180, 67.0971, 20.0, "IDLE", -1, {}, 0};
    unitRegistry[3] = {3, "1122-03 (Clifton)",  "GROUND", 24.8138, 67.0300, 19.0, "IDLE", -1, {}, 0};
    unitRegistry[4] = {4, "CHHIPA-04 (Numaish)","GROUND", 24.8712, 67.0245, 17.5, "IDLE", -1, {}, 0};
    unitRegistry[5] = {5, "DRONE-01 (AgaKhan)", "AIR",    24.8920, 67.0740, 32.0, "IDLE", -1, {}, 0};

    // 3. Build Spatial Quadtree over Karachi (center: 24.88, 67.06, ±0.15 deg)
    auto rebuildQuadtree = [&]() -> Quadtree* {
        Quadtree* qt = new Quadtree({24.88, 67.06, 0.15, 0.15});
        for (const auto& kv : karachiGraph.getNodes()) {
            qt->insert({kv.second.id, kv.second.lat, kv.second.lng, "NODE"});
        }
        for (const auto& kv : unitRegistry) {
            qt->insert({kv.second.id, kv.second.lat, kv.second.lng, "UNIT"});
        }
        return qt;
    };

    // Startup Verification Logs
    double testDist = haversineMeters(24.8607, 67.0011, 24.8920, 67.0740);
    std::cout << "[INIT] Haversine Check (Civil -> Aga Khan): " << testDist << " m\n";

    Quadtree* initTree = rebuildQuadtree();
    auto saddarMatches = initTree->queryRadius(24.8607, 67.0100, 3000.0);
    std::cout << "[INIT] Quadtree Quadrants: " << initTree->countQuadrants()
              << " | 3km Saddar Query Matches: " << saddarMatches.size() << "\n";
    delete initTree;

    RouteResult sampleRoute = karachiGraph.findShortestPath(5, 2);
    std::cout << "[INIT] A* Route (Saddar -> Aga Khan): " << sampleRoute.totalDistanceMeters
              << " m in " << sampleRoute.computeTimeMicros << " microseconds\n";

    // Last route telemetry for GUI inspection
    RouteResult lastRouteTelemetry = sampleRoute;
    std::string lastDispatchSummary = "System ready. Click on the map or use controls to simulate an emergency.";

    MiniServer server(8080);
    server.start([&](const HttpRequest& req) -> std::pair<std::string, std::string> {
        // Serve Web Tactical Dashboard
        if (req.path == "/" || req.path == "/index.html") {
            std::string html = readFile("web/index.html");
            if (html.empty()) {
                return {"text/plain", "Error: web/index.html not found. Run server.exe from the AegisPulse root folder."};
            }
            return {"text/html", html};
        }

        // GET /api/state -> Full city graph, roads, units, quadtree stats & telemetry
        if (req.path == "/api/state") {
            Quadtree* qt = rebuildQuadtree();
            int quadCount = qt->countQuadrants();
            delete qt;

            const auto& nodes = karachiGraph.getNodes();
            const auto& adj = karachiGraph.getAdjList();

            std::string nodesJson = "[";
            bool firstNode = true;
            for (const auto& kv : nodes) {
                const MapNode& n = kv.second;
                if (!firstNode) nodesJson += ",";
                nodesJson += "{\"id\":" + std::to_string(n.id) +
                             ",\"lat\":" + std::to_string(n.lat) +
                             ",\"lng\":" + std::to_string(n.lng) +
                             ",\"type\":\"" + n.type + "\"" +
                             ",\"name\":\"" + escapeJson(n.name) + "\"}";
                firstNode = false;
            }
            nodesJson += "]";

            // Unique undirected road edges
            std::string edgesJson = "[";
            bool firstEdge = true;
            for (const auto& kv : adj) {
                int u = kv.first;
                for (const RoadEdge& e : kv.second) {
                    if (u < e.toNodeId) {
                        if (!firstEdge) edgesJson += ",";
                        edgesJson += "{\"from\":" + std::to_string(u) +
                                     ",\"to\":" + std::to_string(e.toNodeId) +
                                     ",\"distance\":" + std::to_string(e.baseDistance) +
                                     ",\"traffic\":" + std::to_string(e.trafficMultiplier) +
                                     ",\"blocked\":" + std::string(e.isBlocked ? "true" : "false") + "}";
                        firstEdge = false;
                    }
                }
            }
            edgesJson += "]";

            std::string unitsJson = "[";
            bool firstUnit = true;
            for (const auto& kv : unitRegistry) {
                const ResponderUnit& u = kv.second;
                if (!firstUnit) unitsJson += ",";
                std::string rJson = "[";
                for (size_t i = 0; i < u.assignedRoute.size(); ++i) {
                    if (i > 0) rJson += ",";
                    rJson += std::to_string(u.assignedRoute[i]);
                }
                rJson += "]";
                unitsJson += "{\"id\":" + std::to_string(u.id) +
                             ",\"callsign\":\"" + escapeJson(u.callsign) + "\"" +
                             ",\"mode\":\"" + u.mode + "\"" +
                             ",\"lat\":" + std::to_string(u.lat) +
                             ",\"lng\":" + std::to_string(u.lng) +
                             ",\"speedMps\":" + std::to_string(u.speedMps) +
                             ",\"status\":\"" + u.status + "\"" +
                             ",\"targetHospitalId\":" + std::to_string(u.targetHospitalId) +
                             ",\"assignedRoute\":" + rJson + "}";
                firstUnit = false;
            }
            unitsJson += "]";

            std::string lastPathJson = "[";
            for (size_t i = 0; i < lastRouteTelemetry.path.size(); ++i) {
                if (i > 0) lastPathJson += ",";
                lastPathJson += std::to_string(lastRouteTelemetry.path[i]);
            }
            lastPathJson += "]";

            std::string payload = "{"
                "\"nodes\":" + nodesJson + ","
                "\"edges\":" + edgesJson + ","
                "\"units\":" + unitsJson + ","
                "\"metrics\":{"
                    "\"nodeCount\":" + std::to_string(nodes.size()) + ","
                    "\"quadtreeQuadrants\":" + std::to_string(quadCount) + ","
                    "\"lastRouteFound\":" + std::string(lastRouteTelemetry.found ? "true" : "false") + ","
                    "\"lastDistanceMeters\":" + std::to_string(lastRouteTelemetry.totalDistanceMeters) + ","
                    "\"lastNodesExplored\":" + std::to_string(lastRouteTelemetry.nodesExplored) + ","
                    "\"lastComputeMicros\":" + std::to_string(lastRouteTelemetry.computeTimeMicros) + ","
                    "\"lastPath\":" + lastPathJson + ","
                    "\"summary\":\"" + escapeJson(lastDispatchSummary) + "\""
                "}"
            "}";
            return {"application/json", payload};
        }

        // GET /api/quadtree?lat=...&lng=...&radius=...
        if (req.path == "/api/quadtree") {
            double lat = req.query.count("lat") ? std::stod(req.query.at("lat")) : 24.8607;
            double lng = req.query.count("lng") ? std::stod(req.query.at("lng")) : 67.0100;
            double radius = req.query.count("radius") ? std::stod(req.query.at("radius")) : 3000.0;

            Quadtree* qt = rebuildQuadtree();
            auto matches = qt->queryRadius(lat, lng, radius);
            int quadrants = qt->countQuadrants();
            delete qt;

            std::string json = "{\"quadrants\":" + std::to_string(quadrants) + ",\"matches\":[";
            for (size_t i = 0; i < matches.size(); ++i) {
                if (i > 0) json += ",";
                json += "{\"id\":" + std::to_string(matches[i].id) +
                        ",\"lat\":" + std::to_string(matches[i].lat) +
                        ",\"lng\":" + std::to_string(matches[i].lng) +
                        ",\"category\":\"" + matches[i].category + "\"}";
            }
            json += "]}";
            return {"application/json", json};
        }

        // GET /api/route?from=...&to=...
        if (req.path == "/api/route") {
            int fromId = req.query.count("from") ? std::stoi(req.query.at("from")) : 5;
            int toId   = req.query.count("to")   ? std::stoi(req.query.at("to"))   : 2;

            RouteResult res = karachiGraph.findShortestPath(fromId, toId);
            lastRouteTelemetry = res;

            std::string pJson = "[";
            for (size_t i = 0; i < res.path.size(); ++i) {
                if (i > 0) pJson += ",";
                pJson += std::to_string(res.path[i]);
            }
            pJson += "]";

            if (res.found) {
                lastDispatchSummary = "A* computed route (" + std::to_string(static_cast<int>(res.totalDistanceMeters)) +
                                      " m) exploring " + std::to_string(res.nodesExplored) + " nodes in " +
                                      std::to_string(res.computeTimeMicros).substr(0, 5) + " us.";
            } else {
                lastDispatchSummary = "No passable path found between selected nodes (corridor severed).";
            }

            std::string json = "{"
                "\"found\":" + std::string(res.found ? "true" : "false") + ","
                "\"distanceMeters\":" + std::to_string(res.totalDistanceMeters) + ","
                "\"effectiveCost\":" + std::to_string(res.effectiveCost) + ","
                "\"nodesExplored\":" + std::to_string(res.nodesExplored) + ","
                "\"computeTimeMicros\":" + std::to_string(res.computeTimeMicros) + ","
                "\"path\":" + pJson +
            "}";
            return {"application/json", json};
        }

        // GET /api/dispatch?lat=...&lng=...&hospitalId=...
        if (req.path == "/api/dispatch") {
            double incLat = req.query.count("lat") ? std::stod(req.query.at("lat")) : 24.8650;
            double incLng = req.query.count("lng") ? std::stod(req.query.at("lng")) : 67.0300;
            int hospitalId = req.query.count("hospitalId") ? std::stoi(req.query.at("hospitalId")) : 2;

            // 1. Use Quadtree to search within 6 km first, fallback to full fleet
            Quadtree* qt = rebuildQuadtree();
            auto nearby = qt->queryRadius(incLat, incLng, 6000.0);
            delete qt;

            int bestUnitId = -1;
            double bestDist = 1e18;

            for (const auto& sp : nearby) {
                if (sp.category == "UNIT" && unitRegistry.count(sp.id)) {
                    const ResponderUnit& u = unitRegistry[sp.id];
                    double d = haversineMeters(incLat, incLng, u.lat, u.lng);
                    if (d < bestDist) {
                        bestDist = d;
                        bestUnitId = u.id;
                    }
                }
            }
            if (bestUnitId == -1) {
                for (const auto& kv : unitRegistry) {
                    double d = haversineMeters(incLat, incLng, kv.second.lat, kv.second.lng);
                    if (d < bestDist) {
                        bestDist = d;
                        bestUnitId = kv.first;
                    }
                }
            }

            int incidentNodeId = karachiGraph.findNearestNode(incLat, incLng);
            ResponderUnit& chosen = unitRegistry[bestUnitId];

            if (chosen.mode == "AIR") {
                // Air drone flies direct line to incident then hospital
                chosen.assignedRoute = {incidentNodeId, hospitalId};
                chosen.currentWaypointIdx = 0;
                chosen.status = "DISPATCHED";
                chosen.targetHospitalId = hospitalId;
                lastDispatchSummary = "Dispatched " + chosen.callsign + " (AIR DIRECT) to incident near " +
                                      karachiGraph.getNodes().at(incidentNodeId).name + " -> Hospital.";
            } else {
                int unitNodeId = karachiGraph.findNearestNode(chosen.lat, chosen.lng);
                RouteResult toIncident = karachiGraph.findShortestPath(unitNodeId, incidentNodeId);
                RouteResult toHospital = karachiGraph.findShortestPath(incidentNodeId, hospitalId);

                if (toIncident.found && toHospital.found) {
                    std::vector<int> fullPath = toIncident.path;
                    for (size_t i = 1; i < toHospital.path.size(); ++i) {
                        fullPath.push_back(toHospital.path[i]);
                    }
                    chosen.assignedRoute = fullPath;
                    chosen.currentWaypointIdx = 0;
                    chosen.status = "DISPATCHED";
                    chosen.targetHospitalId = hospitalId;

                    lastRouteTelemetry = toHospital;
                    lastRouteTelemetry.path = fullPath;
                    lastRouteTelemetry.totalDistanceMeters = toIncident.totalDistanceMeters + toHospital.totalDistanceMeters;
                    lastRouteTelemetry.computeTimeMicros = toIncident.computeTimeMicros + toHospital.computeTimeMicros;

                    lastDispatchSummary = "Dispatched " + chosen.callsign + " (" +
                                          std::to_string(static_cast<int>(lastRouteTelemetry.totalDistanceMeters)) +
                                          " m total route) via A* in " +
                                          std::to_string(lastRouteTelemetry.computeTimeMicros).substr(0, 5) + " us.";
                } else {
                    lastDispatchSummary = "Road blockade prevents ground dispatch to selected hospital!";
                }
            }

            return {"application/json", "{\"ok\":true,\"unitId\":" + std::to_string(bestUnitId) + "}"};
        }

        // GET /api/block?from=...&to=...&blocked=1|0
        if (req.path == "/api/block") {
            int fromId = req.query.count("from") ? std::stoi(req.query.at("from")) : 6;
            int toId   = req.query.count("to")   ? std::stoi(req.query.at("to"))   : 9;
            bool blk   = req.query.count("blocked") ? (req.query.at("blocked") == "1") : true;

            karachiGraph.setRoadBlocked(fromId, toId, blk);
            lastDispatchSummary = std::string(blk ? "FLOOD BLOCKADE ACTIVATED on road " : "Road restored: ") +
                                  std::to_string(fromId) + " <-> " + std::to_string(toId) + ". Active units rerouting...";

            // Automatically reroute any active GROUND units around the blockade!
            for (auto& kv : unitRegistry) {
                ResponderUnit& u = kv.second;
                if (u.status == "DISPATCHED" && u.mode == "GROUND" && u.targetHospitalId != -1) {
                    int currNearest = karachiGraph.findNearestNode(u.lat, u.lng);
                    RouteResult reroute = karachiGraph.findShortestPath(currNearest, u.targetHospitalId);
                    if (reroute.found) {
                        u.assignedRoute = reroute.path;
                        u.currentWaypointIdx = 0;
                        lastRouteTelemetry = reroute;
                    }
                }
            }
            return {"application/json", "{\"ok\":true}"};
        }

        // GET /api/reset -> Restores all roads & resets units to base stations
        if (req.path == "/api/reset") {
            karachiGraph.resetAllBlockades();
            unitRegistry[1] = {1, "AMB-01 (Saddar)",    "GROUND", 24.8555, 67.0265, 18.0, "IDLE", -1, {}, 0};
            unitRegistry[2] = {2, "EDHI-02 (Gulshan)",  "GROUND", 24.9180, 67.0971, 20.0, "IDLE", -1, {}, 0};
            unitRegistry[3] = {3, "1122-03 (Clifton)",  "GROUND", 24.8138, 67.0300, 19.0, "IDLE", -1, {}, 0};
            unitRegistry[4] = {4, "CHHIPA-04 (Numaish)","GROUND", 24.8712, 67.0245, 17.5, "IDLE", -1, {}, 0};
            unitRegistry[5] = {5, "DRONE-01 (AgaKhan)", "AIR",    24.8920, 67.0740, 32.0, "IDLE", -1, {}, 0};
            lastDispatchSummary = "All monsoon blockades cleared and fleet returned to standby stations.";
            return {"application/json", "{\"ok\":true}"};
        }

        // GET /api/tick -> Advances dispatched vehicles along their assigned waypoints
        if (req.path == "/api/tick") {
            const auto& nodes = karachiGraph.getNodes();
            for (auto& kv : unitRegistry) {
                ResponderUnit& u = kv.second;
                if (u.status == "DISPATCHED" && u.currentWaypointIdx < static_cast<int>(u.assignedRoute.size())) {
                    int targetNodeId = u.assignedRoute[u.currentWaypointIdx];
                    if (nodes.count(targetNodeId)) {
                        const MapNode& target = nodes.at(targetNodeId);
                        double dLat = target.lat - u.lat;
                        double dLng = target.lng - u.lng;
                        double distDeg = std::sqrt(dLat * dLat + dLng * dLng);
                        double stepDeg = (u.mode == "AIR") ? 0.0022 : 0.0014;

                        if (distDeg <= stepDeg) {
                            u.lat = target.lat;
                            u.lng = target.lng;
                            u.currentWaypointIdx++;
                            if (u.currentWaypointIdx >= static_cast<int>(u.assignedRoute.size())) {
                                u.status = "ARRIVED";
                            }
                        } else {
                            u.lat += (dLat / distDeg) * stepDeg;
                            u.lng += (dLng / distDeg) * stepDeg;
                        }
                    }
                }
            }
            return {"application/json", "{\"ok\":true}"};
        }

        return {"application/json", "{\"error\":\"Endpoint not found\"}"};
    });

    return 0;
}
