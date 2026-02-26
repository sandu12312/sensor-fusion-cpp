#include "DataAssociation.h"
#include <cmath>
#include <limits>

DataAssociation::DataAssociation(double gate_distance)
    : gate_distance_(gate_distance) {}

int DataAssociation::find_best_match(const Detection& det,
                                     const std::vector<KalmanTracker>& tracks) const
{
    int    best_idx  = -1;
    double best_dist = gate_distance_;

    for (int i = 0; i < static_cast<int>(tracks.size()); i++) {
        // Predict where this track will be at the detection's timestamp
        // (read-only — we don't modify the track here)
        double dt     = det.timestamp - tracks[i].last_update_time;
        double pred_x = tracks[i].px() + dt * tracks[i].vx();
        double pred_y = tracks[i].py() + dt * tracks[i].vy();

        double dx   = pred_x - det.x;
        double dy   = pred_y - det.y;
        double dist = std::sqrt(dx * dx + dy * dy);

        if (dist < best_dist) {
            best_dist = dist;
            best_idx  = i;
        }
    }

    return best_idx;
}
