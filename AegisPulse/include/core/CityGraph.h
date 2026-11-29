#ifndef CITYGRAPH_H
#define CITYGRAPH_H

#include <unordered_map>
#include <vector>
#include <queue>
#include <string>
#include <cmath>
#include <algorithm>
#include <chrono>
#include "Models.h"
#include "GeoMath.h"

struct RouteResult {
    bool found = false;
    std::vector<int> path;
    double totalDistanceMeters = 0.0;
    double effectiveCost = 0.0;
    int nodesExplored = 0;
    double computeTimeMicros = 0.0;
};

class CityGraph {
private:
    std::unordered_map<int, MapNode> nodes;
    std::unordered_map<int, std::vector<RoadEdge>> adjList;

    struct AStarRecord {
        int nodeId;
        double fScore;
        bool operator>(const AStarRecord& other) const {
            return fScore > other.fScore;
        }
    };

public:
    void addNode(const MapNode& node) {
        nodes[node.id] = node;
    }

    void addRoad(int fromId, int toId, double trafficMultiplier = 1.0, bool bidirectional = true) {
        if (nodes.find(fromId) == nodes.end() || nodes.find(toId) == nodes.end()) {
            return;
        }
        double dist = haversineMeters(
            nodes[fromId].lat, nodes[fromId].lng,
            nodes[toId].lat, nodes[toId].lng
        );
        adjList[fromId].push_back({toId, dist, trafficMultiplier, false});
        if (bidirectional) {
            adjList[toId].push_back({fromId, dist, trafficMultiplier, false});
        }
    }

    bool setRoadBlocked(int fromId, int toId, bool blocked, bool bidirectional = true) {
        bool updated = false;
        if (adjList.count(fromId)) {
            for (auto& edge : adjList[fromId]) {
                if (edge.toNodeId == toId) {
                    edge.isBlocked = blocked;
                    updated = true;
                }
            }
        }
        if (bidirectional && adjList.count(toId)) {
            for (auto& edge : adjList[toId]) {
                if (edge.toNodeId == fromId) {
                    edge.isBlocked = blocked;
                    updated = true;
                }
            }
        }
        return updated;
    }

    void resetAllBlockades() {
        for (auto& kv : adjList) {
            for (auto& edge : kv.second) {
                edge.isBlocked = false;
            }
        }
    }

    RouteResult findShortestPath(int startId, int goalId) const {
        auto startTime = std::chrono::high_resolution_clock::now();
        RouteResult result;

        if (nodes.find(startId) == nodes.end() || nodes.find(goalId) == nodes.end()) {
            return result;
        }

        const MapNode& goalNode = nodes.at(goalId);
        std::priority_queue<AStarRecord, std::vector<AStarRecord>, std::greater<AStarRecord>> openSet;
        std::unordered_map<int, double> gScore;
        std::unordered_map<int, double> realDist;
        std::unordered_map<int, int> cameFrom;
        std::unordered_map<int, bool> closedSet;

        gScore[startId] = 0.0;
        realDist[startId] = 0.0;

        double initialHeuristic = haversineMeters(
            nodes.at(startId).lat, nodes.at(startId).lng,
            goalNode.lat, goalNode.lng
        );
        openSet.push({startId, initialHeuristic});

        while (!openSet.empty()) {
            AStarRecord current = openSet.top();
            openSet.pop();
            int currId = current.nodeId;

            if (closedSet[currId]) continue;
            closedSet[currId] = true;
            result.nodesExplored++;

            if (currId == goalId) {
                result.found = true;
                result.totalDistanceMeters = realDist[goalId];
                result.effectiveCost = gScore[goalId];

                int trace = goalId;
                while (trace != startId) {
                    result.path.push_back(trace);
                    trace = cameFrom[trace];
                }
                result.path.push_back(startId);
                std::reverse(result.path.begin(), result.path.end());
                break;
            }

            auto adjIt = adjList.find(currId);
            if (adjIt == adjList.end()) continue;

            for (const RoadEdge& edge : adjIt->second) {
                if (edge.isBlocked || closedSet[edge.toNodeId]) continue;

                double tentativeG = gScore[currId] + (edge.baseDistance * edge.trafficMultiplier);
                if (!gScore.count(edge.toNodeId) || tentativeG < gScore[edge.toNodeId]) {
                    cameFrom[edge.toNodeId] = currId;
                    gScore[edge.toNodeId] = tentativeG;
                    realDist[edge.toNodeId] = realDist[currId] + edge.baseDistance;

                    const MapNode& neighbor = nodes.at(edge.toNodeId);
                    double hScore = haversineMeters(neighbor.lat, neighbor.lng, goalNode.lat, goalNode.lng);
                    openSet.push({edge.toNodeId, tentativeG + hScore});
                }
            }
        }

        auto endTime = std::chrono::high_resolution_clock::now();
        result.computeTimeMicros = std::chrono::duration<double, std::micro>(endTime - startTime).count();
        return result;
    }

    int findNearestNode(double lat, double lng) const {
        int bestId = -1;
        double bestDist = 1e18;
        for (const auto& kv : nodes) {
            double d = haversineMeters(lat, lng, kv.second.lat, kv.second.lng);
            if (d < bestDist) {
                bestDist = d;
                bestId = kv.first;
            }
        }
        return bestId;
    }

    const std::unordered_map<int, MapNode>& getNodes() const { return nodes; }
    const std::unordered_map<int, std::vector<RoadEdge>>& getAdjList() const { return adjList; }

    void seedKarachiNetwork() {
        // Major Karachi Hospitals
        addNode({1,  24.8607, 67.0011, "HOSPITAL",     "Civil Hospital Karachi", false});
        addNode({2,  24.8920, 67.0740, "HOSPITAL",     "Aga Khan University Hospital", false});
        addNode({3,  24.8520, 67.0439, "HOSPITAL",     "Jinnah Postgraduate Medical Centre (JPMC)", false});
        addNode({11, 24.9255, 67.0345, "HOSPITAL",     "Abbasi Shaheed Hospital", false});
        addNode({12, 24.8325, 67.0405, "HOSPITAL",     "Ziauddin Hospital Clifton", false});

        // Key Karachi Road Intersections & Flyovers
        addNode({4,  24.8712, 67.0245, "INTERSECTION", "Numaish Chowrangi", false});
        addNode({5,  24.8555, 67.0265, "INTERSECTION", "Saddar Empress Market", false});
        addNode({6,  24.8812, 67.0410, "INTERSECTION", "Gurumandir Chowrangi", false});
        addNode({7,  24.8510, 67.0325, "INTERSECTION", "Metropole Hotel Chowk", false});
        addNode({8,  24.8660, 67.0770, "INTERSECTION", "Karsaz Flyover (Shahrah-e-Faisal)", false});
        addNode({9,  24.8975, 67.0650, "INTERSECTION", "Hasan Square", false});
        addNode({10, 24.8138, 67.0300, "INTERSECTION", "Teen Talwar Clifton", false});
        addNode({13, 24.9180, 67.0971, "INTERSECTION", "NIPA Chowrangi Gulshan", false});
        addNode({14, 24.9065, 67.0320, "INTERSECTION", "Liaquatabad No. 10", false});
        addNode({15, 24.8825, 67.1145, "INTERSECTION", "Drigh Road Shahrah-e-Faisal", false});

        // Bidirectional Road Corridors with Karachi traffic multipliers
        addRoad(1, 5, 1.2);   // Civil Hospital <-> Saddar
        addRoad(1, 4, 1.1);   // Civil Hospital <-> Numaish
        addRoad(5, 4, 1.3);   // Saddar <-> Numaish (M.A. Jinnah Rd)
        addRoad(5, 7, 1.1);   // Saddar <-> Metropole
        addRoad(7, 10, 1.0);  // Metropole <-> Teen Talwar
        addRoad(10, 12, 1.0); // Teen Talwar <-> Ziauddin Clifton
        addRoad(7, 12, 1.1);  // Metropole <-> Ziauddin Clifton
        addRoad(7, 3, 1.0);   // Metropole <-> JPMC
        addRoad(3, 8, 1.2);   // JPMC <-> Karsaz (Shahrah-e-Faisal)
        addRoad(4, 6, 1.2);   // Numaish <-> Gurumandir
        addRoad(6, 9, 1.3);   // Gurumandir <-> Hasan Square (University Rd)
        addRoad(6, 14, 1.2);  // Gurumandir <-> Liaquatabad
        addRoad(14, 11, 1.1); // Liaquatabad <-> Abbasi Shaheed Hospital
        addRoad(14, 9, 1.2);  // Liaquatabad <-> Hasan Square
        addRoad(9, 2, 1.0);   // Hasan Square <-> Aga Khan Hospital
        addRoad(8, 2, 1.1);   // Karsaz <-> Aga Khan Hospital
        addRoad(9, 13, 1.2);  // Hasan Square <-> NIPA Gulshan
        addRoad(8, 15, 1.1);  // Karsaz <-> Drigh Road
        addRoad(13, 15, 1.2); // NIPA <-> Drigh Road
    }
};

#endif
