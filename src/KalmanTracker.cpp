#include "KalmanTracker.h"
#include <cmath>
#include <cstring>

int KalmanTracker::next_id = 0;

// ------------------------------------------------------------------
// Construction
// ------------------------------------------------------------------

KalmanTracker::KalmanTracker(double px, double py, double timestamp)
    : id(next_id++), hits(0), missed(0), confirmed(false),
      last_update_time(timestamp)
{
    state_[0] = px;
    state_[1] = py;
    state_[2] = 0.0;   // velocity unknown at creation
    state_[3] = 0.0;

    // Start with large uncertainty so the first measurement dominates
    std::memset(P_, 0, sizeof(P_));
    P_[0][0] = 10.0;
    P_[1][1] = 10.0;
    P_[2][2] = 10.0;
    P_[3][3] = 10.0;
}

// ------------------------------------------------------------------
// Predict step
// ------------------------------------------------------------------

void KalmanTracker::predict(double dt) {
    if (dt <= 0.0) return;

    // State transition: constant-velocity model
    //   px_new = px + vx*dt
    //   vx_new = vx
    state_[0] += state_[2] * dt;
    state_[1] += state_[3] * dt;
    // velocity components stay the same

    // Process noise covariance Q (Singer model with sigma_a = 0.5 m/s²)
    const double sigma_a = 0.5;
    const double s = sigma_a * sigma_a;
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt3 * dt;

    double Q[4][4] = {};
    Q[0][0] = dt4 / 4.0 * s;   Q[0][2] = dt3 / 2.0 * s;
    Q[1][1] = dt4 / 4.0 * s;   Q[1][3] = dt3 / 2.0 * s;
    Q[2][0] = dt3 / 2.0 * s;   Q[2][2] = dt2       * s;
    Q[3][1] = dt3 / 2.0 * s;   Q[3][3] = dt2       * s;

    // P = F*P*F' + Q
    // With the state transition matrix F:
    //   F = [[1, 0, dt, 0],
    //        [0, 1,  0,dt],
    //        [0, 0,  1, 0],
    //        [0, 0,  0, 1]]
    //
    // F*P:  row i of (F*P) = row i of P, except
    //   (F*P)[0][j] = P[0][j] + dt*P[2][j]
    //   (F*P)[1][j] = P[1][j] + dt*P[3][j]
    double FP[4][4];
    for (int j = 0; j < 4; j++) {
        FP[0][j] = P_[0][j] + dt * P_[2][j];
        FP[1][j] = P_[1][j] + dt * P_[3][j];
        FP[2][j] = P_[2][j];
        FP[3][j] = P_[3][j];
    }

    // FP*F':  col j of (FP*F') = col j of FP, except
    //   (FP*F')[i][0] = FP[i][0] + dt*FP[i][2]
    //   (FP*F')[i][1] = FP[i][1] + dt*FP[i][3]
    double FPFt[4][4];
    for (int i = 0; i < 4; i++) {
        FPFt[i][0] = FP[i][0] + dt * FP[i][2];
        FPFt[i][1] = FP[i][1] + dt * FP[i][3];
        FPFt[i][2] = FP[i][2];
        FPFt[i][3] = FP[i][3];
    }

    // P_new = FPFt + Q
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            P_[i][j] = FPFt[i][j] + Q[i][j];
}

// ------------------------------------------------------------------
// Generic 2D measurement update
// ------------------------------------------------------------------
// This handles both position updates (idx0=0, idx1=1)
// and velocity updates (idx0=2, idx1=3) with the same code.

void KalmanTracker::update_2d(double z0, double z1,
                               int idx0, int idx1,
                               double noise_std, double timestamp)
{
    const double r2 = noise_std * noise_std;

    // Innovation:  y = z - H*x
    double y0 = z0 - state_[idx0];
    double y1 = z1 - state_[idx1];

    // Innovation covariance S = H*P*H' + R
    // For this H (two rows, each with a single 1):
    //   S = [[P[i0][i0]+r2,  P[i0][i1]  ],
    //         [P[i1][i0],     P[i1][i1]+r2]]
    double S00 = P_[idx0][idx0] + r2;
    double S01 = P_[idx0][idx1];
    double S10 = P_[idx1][idx0];
    double S11 = P_[idx1][idx1] + r2;

    // S^-1  (2x2 analytic inverse)
    double det = S00 * S11 - S01 * S10;
    double Si00 =  S11 / det;
    double Si01 = -S01 / det;
    double Si10 = -S10 / det;
    double Si11 =  S00 / det;

    // Kalman gain K = P*H'*S^-1  (4x2)
    // P*H' columns are just columns idx0 and idx1 of P
    double K[4][2];
    for (int i = 0; i < 4; i++) {
        double ph0 = P_[i][idx0];
        double ph1 = P_[i][idx1];
        K[i][0] = ph0 * Si00 + ph1 * Si10;
        K[i][1] = ph0 * Si01 + ph1 * Si11;
    }

    // State update:  x = x + K*y
    for (int i = 0; i < 4; i++)
        state_[i] += K[i][0] * y0 + K[i][1] * y1;

    // Covariance update:  P = (I - K*H) * P
    // (K*H)[i][j] = K[i][0] if j==idx0, K[i][1] if j==idx1, 0 otherwise
    double IKH[4][4];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            IKH[i][j] = (i == j ? 1.0 : 0.0);
    for (int i = 0; i < 4; i++) {
        IKH[i][idx0] -= K[i][0];
        IKH[i][idx1] -= K[i][1];
    }

    double P_new[4][4] = {};
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            for (int k = 0; k < 4; k++)
                P_new[i][j] += IKH[i][k] * P_[k][j];

    std::memcpy(P_, P_new, sizeof(P_));

    last_update_time = timestamp;
}

// ------------------------------------------------------------------
// Public update wrappers
// ------------------------------------------------------------------

void KalmanTracker::update_position(double px, double py,
                                    double noise_std, double timestamp)
{
    update_2d(px, py, 0, 1, noise_std, timestamp);
    hits++;
    missed = 0;
    confirmed = confirmed || (hits >= 3);
}

void KalmanTracker::update_velocity(double vx, double vy,
                                    double noise_std, double timestamp)
{
    update_2d(vx, vy, 2, 3, noise_std, timestamp);
    // hits / confirmed / missed are NOT changed here — the radar position
    // update (called just before this) already incremented them.
}
