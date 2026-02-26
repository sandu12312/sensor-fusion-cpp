#pragma once

// Constant-velocity Kalman filter in 2D.
//
// State vector: x = [px, py, vx, vy]
//
// Motion model (constant velocity + small acceleration noise):
//   px(t+dt) = px(t) + vx(t)*dt
//   vx(t+dt) = vx(t)              (+ process noise)
//
// Measurement model: sensors observe a subset of the state:
//   position-only sensors  -> H selects [px, py]
//   velocity-only sensors  -> H selects [vx, vy]

class KalmanTracker {
public:
    static int next_id;

    int    id;
    int    hits;            // total number of sensor updates received
    int    missed;          // consecutive timesteps without any update
    bool   confirmed;       // true after MIN_HITS updates
    double last_update_time;

    KalmanTracker(double px, double py, double timestamp);

    // Advance the state estimate by dt seconds
    void predict(double dt);

    // Update with a position measurement  (camera / ultrasonic)
    void update_position(double px, double py, double noise_std, double timestamp);

    // Update with a velocity measurement  (radar)
    void update_velocity(double vx, double vy, double noise_std, double timestamp);

    double px() const { return state_[0]; }
    double py() const { return state_[1]; }
    double vx() const { return state_[2]; }
    double vy() const { return state_[3]; }

private:
    double state_[4];   // [px, py, vx, vy]
    double P_[4][4];    // state covariance

    // Generic 2D measurement update.
    // idx0, idx1: which state variables are being observed (e.g. 0,1 for position)
    void update_2d(double z0, double z1, int idx0, int idx1,
                   double noise_std, double timestamp);
};
