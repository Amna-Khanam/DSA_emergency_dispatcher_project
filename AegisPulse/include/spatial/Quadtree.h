#ifndef QUADTREE_H
#define QUADTREE_H

#include <vector>
#include <string>
#include <cmath>
#include "../core/GeoMath.h"

struct SpatialPoint {
    int id;
    double lat;
    double lng;
    std::string category; // "NODE" or "UNIT"
};

struct BoundingBox {
    double centerLat;
    double centerLng;
    double halfLat;
    double halfLng;

    bool contains(double lat, double lng) const {
        return (lat >= centerLat - halfLat && lat <= centerLat + halfLat &&
                lng >= centerLng - halfLng && lng <= centerLng + halfLng);
    }

    bool intersects(const BoundingBox& other) const {
        return !(other.centerLat - other.halfLat > centerLat + halfLat ||
                 other.centerLat + other.halfLat < centerLat - halfLat ||
                 other.centerLng - other.halfLng > centerLng + halfLng ||
                 other.centerLng + other.halfLng < centerLng - halfLng);
    }
};

class Quadtree {
private:
    static const int CAPACITY = 4;
    BoundingBox boundary;
    std::vector<SpatialPoint> points;
    bool divided;

    Quadtree* northWest;
    Quadtree* northEast;
    Quadtree* southWest;
    Quadtree* southEast;

    void subdivide() {
        double qLat = boundary.halfLat / 2.0;
        double qLng = boundary.halfLng / 2.0;
        double cLat = boundary.centerLat;
        double cLng = boundary.centerLng;

        northWest = new Quadtree({cLat + qLat, cLng - qLng, qLat, qLng});
        northEast = new Quadtree({cLat + qLat, cLng + qLng, qLat, qLng});
        southWest = new Quadtree({cLat - qLat, cLng - qLng, qLat, qLng});
        southEast = new Quadtree({cLat - qLat, cLng + qLng, qLat, qLng});
        divided = true;
    }

public:
    Quadtree(const BoundingBox& box)
        : boundary(box), divided(false),
          northWest(nullptr), northEast(nullptr),
          southWest(nullptr), southEast(nullptr) {}

    ~Quadtree() {
        delete northWest;
        delete northEast;
        delete southWest;
        delete southEast;
    }

    bool insert(const SpatialPoint& pt) {
        if (!boundary.contains(pt.lat, pt.lng)) {
            return false;
        }
        if (static_cast<int>(points.size()) < CAPACITY) {
            points.push_back(pt);
            return true;
        }
        if (!divided) {
            subdivide();
        }
        if (northWest->insert(pt)) return true;
        if (northEast->insert(pt)) return true;
        if (southWest->insert(pt)) return true;
        if (southEast->insert(pt)) return true;
        return false;
    }

    void queryRange(const BoundingBox& range, std::vector<SpatialPoint>& found) const {
        if (!boundary.intersects(range)) {
            return;
        }
        for (const auto& pt : points) {
            if (range.contains(pt.lat, pt.lng)) {
                found.push_back(pt);
            }
        }
        if (divided) {
            northWest->queryRange(range, found);
            northEast->queryRange(range, found);
            southWest->queryRange(range, found);
            southEast->queryRange(range, found);
        }
    }

    std::vector<SpatialPoint> queryRadius(double centerLat, double centerLng, double radiusMeters) const {
        double latDelta = radiusMeters / 111320.0;
        double lngDelta = radiusMeters / (111320.0 * std::cos(deg2rad(centerLat)));

        BoundingBox searchBox = {centerLat, centerLng, latDelta, lngDelta};
        std::vector<SpatialPoint> candidates;
        queryRange(searchBox, candidates);

        std::vector<SpatialPoint> exactMatches;
        for (const auto& pt : candidates) {
            if (haversineMeters(centerLat, centerLng, pt.lat, pt.lng) <= radiusMeters) {
                exactMatches.push_back(pt);
            }
        }
        return exactMatches;
    }

    int countQuadrants() const {
        if (!divided) return 1;
        return 1 + northWest->countQuadrants() + northEast->countQuadrants() +
                   southWest->countQuadrants() + southEast->countQuadrants();
    }
};

#endif
