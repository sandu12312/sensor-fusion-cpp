#pragma once
#include "DataTypes.h"
#include "KalmanTracker.h"
#include <vector>

// Nearest-neighbour data association with a distance gate.
//
// For each incoming detection we find the closest existing track
// (using the track's predicted position at the detection timestamp).
// If no track is within gate_distance, we return -1 and the caller
// should create a new track.

class DataAssociation {
public:
    explicit DataAssociation(double gate_distance = 5.0);

    // Returns the index of the best matching track, or -1 if none.
    int find_best_match(const Detection& det,
                        const std::vector<KalmanTracker>& tracks) const;

private:
    double gate_distance_;
};
