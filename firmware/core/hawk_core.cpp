// Each class mirrors its namesake in scripts/navigator.py, where the reasoning behind the constants is written down.
#include "hawk_core.h"

#include <cmath>
#include <stdlib.h>
#include <string.h>

namespace hawk {

static const real G = 9.80665f, PI_ = 3.14159265358979f;
static const real CRUMB = 0.10f, LAG = 0.06f;
static const real RETURN_SPEED = 1.2f, SWEEP = 1.8f, CROSS_SPEED = 0.9f, SETTLE = 0.2f, AHEAD = 2.5f, LOST_SIGMA = 6.0f;
static const real MAP_HEIGHT = 0.5f;        // first crumb once this high
static const uint8_t CROSSINGS = 2;

static inline real sq(real v) { return v * v; }
static inline real root(real v) { return std::sqrt(v); }
static inline real norm(real a, real b) { return std::sqrt(a * a + b * b); }
static inline real clip(real v, real lo, real hi) { return v < lo ? lo : v > hi ? hi : v; }
static inline real wrap(real a) { return std::remainder(a, 2 * PI_); }

static real median5(const real *in, uint8_t n)
{
    real v[5];
    for (uint8_t i = 0; i < n; i++) {
        uint8_t j = i;
        for (; j > 0 && v[j - 1] > in[i]; j--) {
            v[j] = v[j - 1];
        }
        v[j] = in[i];
    }
    return n % 2 ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

// Eigenvalues and unit eigenvectors of a symmetric 2x2 matrix, smallest first; axes[i] belongs to size[i].
static void eigen2(const real m[2][2], real size[2], real axes[2][2])
{
    const real mean = 0.5f * (m[0][0] + m[1][1]), diff = 0.5f * (m[0][0] - m[1][1]);
    const real b = 0.5f * (m[0][1] + m[1][0]), r = norm(diff, b);
    const real a = 0.5f * std::atan2(b, diff);
    size[0] = mean - r;
    size[1] = mean + r;
    axes[1][0] = std::cos(a);
    axes[1][1] = std::sin(a);
    axes[0][0] = -axes[1][1];
    axes[0][1] = axes[1][0];
}

static void cholesky2(const real m[2][2], real scale, real l[3])
{
    l[0] = root(m[0][0] * scale);
    l[1] = m[1][0] * scale / l[0];
    const real rest = m[1][1] * scale - sq(l[1]);
    l[2] = root(rest > 0 ? rest : 0);
}

void Random::seed(uint32_t v)
{
    s = v * 2654435761u + 1;
    s = s ? s : 1;
    have_spare = false;
    for (uint8_t i = 0; i < 8; i++) {
        uniform();
    }
}

real Random::uniform()
{
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return real(s >> 8) * (1.0f / 16777216.0f);
}

real Random::normal()
{
    if (have_spare) {
        have_spare = false;
        return spare;
    }
    real a, b, r;
    do {
        a = 2 * uniform() - 1;
        b = 2 * uniform() - 1;
        r = a * a + b * b;
    } while (r >= 1 || r <= 0);
    const real k = root(-2 * std::log(r) / r);
    spare = b * k;
    have_spare = true;
    return a * k;
}

// ---- horizontal EKF ----------------------------------------------------------------------------------------------

static const real GUST_TAU = 3.0f, RAMP_TAU = 10.0f;

void HorizontalEKF::init(real drag_nominal)
{
    static const real sigma[N] = {.05f, .05f, .05f, .05f, 2, 2, .02f, .02f, .085f, .085f, .052f, .03f, .1f, .1f, 0, 0};
    memset(x, 0, sizeof(x));
    memset(cov, 0, sizeof(cov));
    for (uint8_t i = 0; i < N; i++) {
        cov[i][i] = sq(sigma[i]);
    }
    drag = drag_nominal;
    tilt_noise = 2 * sq(.085f) / 30;
    gust = 0.2f;
    gust_var = 0.04f;
    gust_ready = gps_lost = false;
}

void HorizontalEKF::predict(real dt, const real f_level[3], real yaw, const real *wind_map)
{
    const real c = std::cos(yaw - x[D]), s = std::sin(yaw - x[D]);
    const real ax = f_level[0] - x[B] - x[T], ay = f_level[1] - x[B + 1] - x[T + 1];
    const real keep = std::exp(-dt / 30), calm = std::exp(-dt / GUST_TAU), fade = std::exp(-dt / RAMP_TAU);
    const real pull = wind_map ? dt / 60 : 0;

    // The transition matrix is nearly diagonal, so store only what is not zero.
    struct Entry { uint8_t row, col; real v; } F[32];
    uint8_t n = 0;
    auto put = [&](uint8_t row, uint8_t col, real v) { F[n++] = {row, col, v}; };
    for (uint8_t i = 0; i < N; i++) {
        put(i, i, i == W || i == W + 1 ? 1 - pull : i == T || i == T + 1 ? keep : i == U || i == U + 1 ? calm : i >= A ? fade : 1);
    }
    put(P, V, dt);
    put(P + 1, V + 1, dt);
    for (uint8_t from = B; from <= T; from += T - B) {
        put(V, from, -c * dt);
        put(V, from + 1, s * dt);
        put(V + 1, from, -s * dt);
        put(V + 1, from + 1, -c * dt);
    }
    put(V, D, (s * ax + c * ay) * dt);
    put(V + 1, D, -(c * ax - s * ay) * dt);
    put(W, A, dt);
    put(W + 1, A + 1, dt);

    x[P] += x[V] * dt;
    x[P + 1] += x[V + 1] * dt;
    x[V] += (c * ax - s * ay) * dt;
    x[V + 1] += (s * ax + c * ay) * dt;
    for (uint8_t i = 0; i < 2; i++) {
        x[T + i] *= keep;
        x[U + i] *= calm;
        x[W + i] += x[A + i] * dt;
        x[A + i] *= fade;
        if (wind_map) {
            x[W + i] += (wind_map[i] - x[W + i]) * pull;
        }
    }

    static real FP[N][N];               // 1 kB is too much for a flight controller's stack, and only one thread runs this
    memset(FP, 0, sizeof(FP));
    for (uint8_t e = 0; e < n; e++) {
        for (uint8_t j = 0; j < N; j++) {
            FP[F[e].row][j] += F[e].v * cov[F[e].col][j];
        }
    }
    memset(cov, 0, sizeof(cov));
    for (uint8_t e = 0; e < n; e++) {
        for (uint8_t i = 0; i < N; i++) {
            cov[i][F[e].row] += FP[i][F[e].col] * F[e].v;
        }
    }
    const real g = 2 * sq(gust) / GUST_TAU, tilt = tilt_noise, change = sq(0.01f);
    const real q[N] = {1e-6f, 1e-6f, sq(.05f), sq(.05f), change, change, 1e-10f, 1e-10f, tilt, tilt, sq(.0045f), 1e-8f, g, g, 0, 0};
    for (uint8_t i = 0; i < N; i++) {
        cov[i][i] += q[i] * dt;
    }
}

real HorizontalEKF::update(uint8_t m, const real *r, const real (*H)[N], const real *noise)
{
    real PH[N][4] = {}, S[4][4] = {}, inv[4][4] = {}, gain[N][4] = {}, KS[N][4] = {};
    for (uint8_t i = 0; i < N; i++) {
        for (uint8_t k = 0; k < m; k++) {
            for (uint8_t j = 0; j < N; j++) {
                PH[i][k] += cov[i][j] * H[k][j];
            }
        }
    }
    for (uint8_t a = 0; a < m; a++) {
        for (uint8_t b = 0; b < m; b++) {
            for (uint8_t j = 0; j < N; j++) {
                S[a][b] += H[a][j] * PH[j][b];
            }
        }
        S[a][a] += noise[a];
        inv[a][a] = 1;
    }
    // Gauss-Jordan; S is positive definite, so no pivoting. The pivots multiply to its determinant.
    real M[4][4], log_det = 0, fit = 0;
    memcpy(M, S, sizeof(M));
    for (uint8_t p = 0; p < m; p++) {
        const real d = M[p][p];
        log_det += std::log(d);
        for (uint8_t j = 0; j < m; j++) {
            M[p][j] /= d;
            inv[p][j] /= d;
        }
        for (uint8_t i = 0; i < m; i++) {
            const real f = M[i][p];
            if (i != p) {
                for (uint8_t j = 0; j < m; j++) {
                    M[i][j] -= f * M[p][j];
                    inv[i][j] -= f * inv[p][j];
                }
            }
        }
    }
    for (uint8_t i = 0; i < N; i++) {
        if (gps_lost && (i == D || i == K)) {
            continue;       // without GPS nothing checks these two, and small model errors would slowly drag them away
        }
        for (uint8_t k = 0; k < m; k++) {
            for (uint8_t j = 0; j < m; j++) {
                gain[i][k] += PH[i][j] * inv[j][k];
            }
        }
    }
    for (uint8_t i = 0; i < N; i++) {
        for (uint8_t k = 0; k < m; k++) {
            x[i] += gain[i][k] * r[k];
            for (uint8_t j = 0; j < m; j++) {
                KS[i][k] += gain[i][j] * S[j][k];
            }
        }
    }
    // (I-KH) P (I-KH)' + K R K' multiplied out, which holds for any gain
    for (uint8_t i = 0; i < N; i++) {
        for (uint8_t j = 0; j <= i; j++) {
            real v = 0.5f * (cov[i][j] + cov[j][i]);
            for (uint8_t k = 0; k < m; k++) {
                v += (KS[i][k] - PH[i][k]) * gain[j][k] - gain[i][k] * PH[j][k];
            }
            cov[i][j] = cov[j][i] = v;
        }
    }
    for (uint8_t a = 0; a < m; a++) {
        for (uint8_t b = 0; b < m; b++) {
            fit += r[a] * inv[a][b] * r[b];
        }
    }
    return -0.5f * (fit + log_det);
}

real HorizontalEKF::update_drag(const real f_body[3], real yaw, real ratio)
{
    const real c = std::cos(yaw - x[D]), s = std::sin(yaw - x[D]);
    const real k = drag * ratio * (1 + x[K]);
    const real ax = x[V] - x[W] - x[U], ay = x[V + 1] - x[W + 1] - x[U + 1];
    const real RT[2][2] = {{c, s}, {-s, c}};
    const real bx = c * ax + s * ay, by = -s * ax + c * ay;     // airspeed in the body frame
    real H[2][N] = {};
    for (uint8_t i = 0; i < 2; i++) {
        for (uint8_t j = 0; j < 2; j++) {
            H[i][V + j] = -k * RT[i][j];
            H[i][W + j] = H[i][U + j] = k * RT[i][j];
        }
        H[i][B + i] = 1;
    }
    H[0][D] = k * (-s * ax + c * ay);
    H[1][D] = k * (-c * ax - s * ay);
    H[0][K] = -drag * ratio * bx;
    H[1][K] = -drag * ratio * by;
    const real r[2] = {f_body[0] + k * bx - x[B], f_body[1] + k * by - x[B + 1]};
    const real noise[2] = {sq(0.15f), sq(0.15f)};
    return update(2, r, H, noise);
}

void HorizontalEKF::learn_gust(real dt, const real f_body[3], real yaw, real ratio, const real ground_vel[2])
{
    const real c = std::cos(yaw - x[D]), s = std::sin(yaw - x[D]), k = drag * ratio * (1 + x[K]);
    const real fx = (f_body[0] - x[B]) / k, fy = (f_body[1] - x[B + 1]) / k;
    const real wind[2] = {ground_vel[0] + c * fx - s * fy, ground_vel[1] + s * fx + c * fy};
    real spread = 0;
    for (uint8_t i = 0; i < 2; i++) {
        if (!gust_ready) {
            gust_mean[i] = wind[i];
        }
        gust_mean[i] += (wind[i] - gust_mean[i]) * dt / 10;
        spread += sq(wind[i] - gust_mean[i]);
    }
    gust_ready = true;
    gust_var += (0.5f * spread - gust_var) * dt / 20;
    const real var = gust_var - sq(0.2f);           // GPS and accelerometer noise
    gust = root(var > sq(0.05f) ? var : sq(0.05f));
}

void HorizontalEKF::update_gps(const real pos[2], const real vel[2])
{
    real H[4][N] = {};
    H[0][P] = H[1][P + 1] = H[2][V] = H[3][V + 1] = 1;
    const real r[4] = {pos[0] - x[P], pos[1] - x[P + 1], vel[0] - x[V], vel[1] - x[V + 1]};
    const real noise[4] = {sq(0.6f), sq(0.6f), sq(0.1f), sq(0.1f)};
    update(4, r, H, noise);
}

// ---- wind models -------------------------------------------------------------------------------------------------

void WindModels::init(const HorizontalEKF &ekf)
{
    models[0] = ekf;
    score[0] = since = 0;
    n = 1;
    map_valid = true;
}

void WindModels::step(real dt, const real f_level[3], const real f_body[3], real yaw, real ratio, const real wind_map[2], HorizontalEKF &out)
{
    static const real EVERY = 2.5f, PRIOR = -3.912023f /* log 0.02 */, RAMP = 0.15f;
    static const uint8_t N = HorizontalEKF::N;
    since += dt;
    if (since > EVERY) {
        since = 0;
        models[n] = models[0];
        for (uint8_t a = HorizontalEKF::A; a < N; a++) {
            for (uint8_t b = HorizontalEKF::A; b < N; b++) {
                models[n].cov[a][b] += a == b ? sq(RAMP) : 0;
            }
        }
        score[n++] = score[0] + PRIOR;
        if (n > KEEP + 1) {
            uint8_t worst = 1;
            for (uint8_t i = 2; i < n - 1; i++) {
                worst = score[i] < score[worst] ? i : worst;
            }
            for (uint8_t i = worst; i < n - 1; i++) {
                models[i] = models[i + 1];
                score[i] = score[i + 1];
            }
            n--;
        }
    }
    real best_score = -1e30f, total = 0, w[KEEP + 2];
    uint8_t best = 0;
    for (uint8_t i = 0; i < n; i++) {
        models[i].predict(dt, f_level, yaw, map_valid && i == 0 ? wind_map : nullptr);
        score[i] += models[i].update_drag(f_body, yaw, ratio);
        if (score[i] > best_score) {
            best_score = score[i];
            best = i;
        }
    }
    for (uint8_t i = 0; i < n; i++) {
        total += w[i] = std::exp(score[i] - best_score);
    }
    memset(out.x, 0, sizeof(out.x));
    memset(out.cov, 0, sizeof(out.cov));
    for (uint8_t i = 0; i < n; i++) {
        w[i] /= total;
        score[i] -= best_score;         // only differences count, and a float would lose them in a growing sum
        for (uint8_t a = 0; a < N; a++) {
            out.x[a] += w[i] * models[i].x[a];
        }
    }
    for (uint8_t i = 0; i < n; i++) {
        for (uint8_t a = 0; a < N; a++) {
            for (uint8_t b = 0; b < N; b++) {
                out.cov[a][b] += w[i] * (models[i].cov[a][b] + (models[i].x[a] - out.x[a]) * (models[i].x[b] - out.x[b]));
            }
        }
    }
    if (w[0] < 0.05f) {
        if (best != 0) {
            models[0] = models[best];
        }
        score[0] = since = 0;
        n = 1;
        map_valid = false;              // the wind stored in the crumbs is out of date
    }
}

void WindModels::remove_tilt(HorizontalEKF &out, real tilt[2])
{
    for (uint8_t i = 0; i < 2; i++) {
        tilt[i] = out.x[out.T + i];
        out.x[out.T + i] = 0;
        for (uint8_t m = 0; m < n; m++) {
            models[m].x[out.T + i] -= tilt[i];
        }
    }
}

// ---- height ------------------------------------------------------------------------------------------------------

void Vertical::init(real rest_height, real offset)
{
    memset(x, 0, sizeof(x));
    memset(cov, 0, sizeof(cov));
    x[0] = agl = rest_height;
    tof_offset = offset;
    cov[0][0] = cov[1][1] = 1e-4f;
    cov[2][2] = sq(.05f);
    cov[3][3] = 1e-8f;
    sigma = 0.012f;
    n_recent = far = 0;
}

void Vertical::rest(real dt, real f_up)
{
    x[2] += (f_up - G - x[2]) * dt / 2;
    cov[2][2] = sq(0.005f);
}

real Vertical::step(real dt, real f_up, real tof, real cos_tilt, bool clear)
{
    const real old_vz = x[1], bias = x[2];
    x[0] += old_vz * dt + 0.5f * (f_up - G) * dt * dt;
    x[1] += (f_up - G - bias) * dt;
    real FP[4][4];
    for (uint8_t j = 0; j < 4; j++) {
        FP[0][j] = cov[0][j] + dt * cov[1][j];
        FP[1][j] = cov[1][j] - dt * cov[2][j];
        FP[2][j] = cov[2][j];
        FP[3][j] = cov[3][j];
    }
    for (uint8_t i = 0; i < 4; i++) {
        cov[i][0] = FP[i][0] + dt * FP[i][1];
        cov[i][1] = FP[i][1] - dt * FP[i][2];
        cov[i][2] = FP[i][2];
        cov[i][3] = FP[i][3];
    }
    cov[0][0] += 1e-8f;
    cov[1][1] += sq(.03f) * dt;
    cov[2][2] += 1e-7f * dt;
    if (!(tof >= 0)) {
        return 0;
    }
    const real seen = (tof + tof_offset) * cos_tilt;
    real r = seen - (x[0] - x[3]);
    far = std::fabs(r) > 0.40f ? far + 1 : 0;
    if (far > 25) {                     // half a second is no reflection: altitude has come loose
        x[0] = seen + x[3];
        x[1] = 0;
        far = 0;
        r = 0;
    }
    if (std::fabs(r) > 0.40f) {         // long is multipath, short is the side of an obstacle, neither is ground
        return 0;
    }
    if (n_recent == 5) {
        memmove(recent, recent + 1, 4 * sizeof(real));
        n_recent = 4;
    }
    recent[n_recent++] = r;
    const real gate = 1.7f * sigma > 0.026f ? 1.7f * sigma : 0.026f, middle = median5(recent, n_recent);
    real found = 0;
    if (clear && n_recent == 5 && std::fabs(middle) > gate) {
        x[3] -= middle;
        cov[3][3] += sq(sigma);
        n_recent = 0;
        found = -middle;
        r -= middle;
    } else if (std::fabs(r) > 3 * sigma) {
        return 0;
    } else {
        sigma = clip(root(0.97f * sq(sigma) + 0.03f * r * r), 0.009f, 0.035f);
    }
    agl = seen;
    real PH[4], gain[4];
    for (uint8_t i = 0; i < 4; i++) {
        PH[i] = cov[i][0] - cov[i][3];
    }
    const real S = PH[0] - PH[3] + sq(sigma);
    for (uint8_t i = 0; i < 4; i++) {
        gain[i] = PH[i] / S;
        x[i] += gain[i] * r;
    }
    for (uint8_t i = 0; i < 4; i++) {
        for (uint8_t j = 0; j < 4; j++) {
            cov[i][j] -= 0.5f * (gain[i] * PH[j] + gain[j] * PH[i]);
        }
    }
    return found;
}

// ---- obstacle detours --------------------------------------------------------------------------------------------

void Planner::init()
{
    state = CLEAR;
    detour_dir = 1;
    approach = corner[0] = corner[1] = 0;
    have_goal = false;
}

void Planner::command(const real pos[2], const real goal[2], real yaw, const real ir[5], real max_speed, real &speed, real &rate)
{
    static const real BRAKE_M = 0.48f, SIDESTEP_M = 1.25f;
    const real right = ir[0] < ir[1] ? ir[0] : ir[1], left = ir[3] < ir[4] ? ir[3] : ir[4];
    const real side_min = right < left ? right : left, front = side_min < ir[2] ? side_min : ir[2];
    bool detour = state == SIDESTEP || state == PASS;
    if (!have_goal || last_goal[0] < goal[0] || last_goal[0] > goal[0] || last_goal[1] < goal[1] || last_goal[1] > goal[1]) {
        have_goal = true;
        last_goal[0] = goal[0];
        last_goal[1] = goal[1];
        state = detour ? state : CLEAR;
    }
    if (detour && norm(pos[0] - corner[0], pos[1] - corner[1]) < 0.12f) {
        if (state == SIDESTEP) {
            state = PASS;
            corner[0] = pos[0] + 1.4f * std::cos(approach);
            corner[1] = pos[1] + 1.4f * std::sin(approach);
        } else {
            state = CLEAR;
        }
    }
    detour = state == SIDESTEP || state == PASS;
    const real *to = detour ? corner : last_goal;
    const real dist = norm(to[0] - pos[0], to[1] - pos[1]), bearing = std::atan2(to[1] - pos[1], to[0] - pos[0]);
    const real error = wrap(bearing - yaw);
    rate = clip(TURN_GAIN * error, -2.2f, 2.2f);
    speed = 0;
    if (std::fabs(error) > 20 * PI_ / 180) {        // while pivoting, the scan sweeps across unrelated obstacles
        return;
    }
    if (front < BRAKE_M) {
        real distance = SIDESTEP_M;
        if (state == SIDESTEP) {
            detour_dir = -detour_dir;
            distance = 2 * SIDESTEP_M;
        } else if (state == PASS) {
            distance = 0.4f;
        } else {
            approach = bearing;
            detour_dir = left >= right ? 1 : -1;
        }
        const real a = approach + detour_dir * PI_ / 2;
        corner[0] = pos[0] + distance * std::cos(a);
        corner[1] = pos[1] + distance * std::sin(a);
        state = SIDESTEP;
        rate = 0;
        return;
    }
    if (detour) {
        speed = 0.1f + dist < 0.45f ? 0.1f + dist : 0.45f;
        return;
    }
    state = front < WARN ? WARNING : CLEAR;
    const real top = state == WARNING ? 0.28f : max_speed, near = 0.15f + dist * 1.1f;
    speed = near < top ? near : top;
}

// ---- terrain matching --------------------------------------------------------------------------------------------

static const real CELL = 0.2f, MARGIN = 6.0f, BUCKET = 2.0f;
static const uint16_t NONE = 0xFFFF;

bool TerrainFilter::allocate(uint16_t max_crumbs)
{
    part = (Particle *)calloc(N, sizeof(Particle));
    other = (Particle *)calloc(N, sizeof(Particle));
    w = (real *)calloc(N, sizeof(real));
    next = (uint16_t *)calloc(max_crumbs, sizeof(uint16_t));
    return part && other && w && next;
}

uint16_t TerrainFilter::hash(int32_t i, int32_t j)
{
    return (uint32_t(i) * 31u + uint32_t(j)) % HEADS;
}

void TerrainFilter::init(const Config &c, const real pos[2], real pos_var, const real vel_cov[2][2], Crumb *trail, uint16_t count)
{
    cfg = &c;
    rng.seed(c.seed);
    crumbs = trail;
    n_crumbs = count;
    real l[3];
    cholesky2(vel_cov, 1, l);
    for (uint16_t i = 0; i < N; i++) {
        real *x = part[i].x;
        const real a = rng.normal(), b = rng.normal();
        x[0] = pos[0] + root(pos_var) * rng.normal();
        x[1] = pos[1] + root(pos_var) * rng.normal();
        x[2] = l[0] * a;
        x[3] = l[1] * a + l[2] * b;
        x[4] = 0.01f * rng.normal();
        w[i] = 1.0f / N;
    }
    offset_var = sq(0.01f);
    offset = 0;

    for (uint16_t h = 0; h < HEADS; h++) {
        head[h] = NONE;
    }
    origin[0] = trail[0].x;
    origin[1] = trail[0].y;
    real ring[40];
    uint8_t n_ring = 0;
    for (uint16_t i = 0; i < count; i++) {
        Crumb &k = trail[i];
        origin[0] = k.x < origin[0] ? k.x : origin[0];
        origin[1] = k.y < origin[1] ? k.y : origin[1];
        const uint16_t slot = hash(int32_t(std::floor(k.x / BUCKET)), int32_t(std::floor(k.y / BUCKET)));
        next[i] = head[slot];
        head[slot] = i;
        k.lo = k.hi = k.h;
        for (int8_t d = -2; d <= 2; d++) {
            const int32_t j = int32_t(i) + d;
            const real h = trail[j < 0 ? 0 : j >= count ? count - 1 : j].h;
            k.lo = h < k.lo ? h : k.lo;
            k.hi = h > k.hi ? h : k.hi;
        }
        const real out = norm(k.x, k.y);
        if (i < 40 && out > c.pad_radius + 0.2f && out < c.pad_radius + 1.1f) {
            uint8_t j = n_ring++;
            for (; j > 0 && ring[j - 1] > k.h; j--) {
                ring[j] = ring[j - 1];
            }
            ring[j] = k.h;
        }
    }
    origin[0] -= MARGIN;
    origin[1] -= MARGIN;
    if (c.pad) {
        // Around home the pad's exact shape is known, which beats crumbs 0.1 m apart along one line.
        floor_h = n_ring ? 0.5f * (ring[n_ring / 2] + ring[(n_ring - 1) / 2]) : -c.pad_height;
        for (uint16_t i = 0; i < count; i++) {
            if (norm(trail[i].x, trail[i].y) < c.pad_radius + 0.3f) {
                trail[i].lo = trail[i].hi = floor_h;
            }
        }
    }
}

// Closest crumb to the centre of the position's 0.2 m cell, or -1 beyond 10 m, where the map says nothing anyway.
int32_t TerrainFilter::nearest(real px, real py) const
{
    px = origin[0] + CELL * std::rint((px - origin[0]) / CELL);
    py = origin[1] + CELL * std::rint((py - origin[1]) / CELL);
    const int32_t ci = int32_t(std::floor(px / BUCKET)), cj = int32_t(std::floor(py / BUCKET));
    int32_t best = -1;
    real best_d2 = sq(10.0f);
    for (int32_t ring = 0; ring <= 5; ring++) {
        for (int32_t i = -ring; i <= ring; i++) {
            const int32_t hop = i == -ring || i == ring ? 1 : 2 * ring;
            for (int32_t j = -ring; j <= ring; j += hop) {
                // A shared slot only adds candidates that lose on distance.
                for (uint16_t k = head[hash(ci + i, cj + j)]; k != NONE; k = next[k]) {
                    const real d2 = sq(crumbs[k].x - px) + sq(crumbs[k].y - py);
                    if (d2 < best_d2) {
                        best_d2 = d2;
                        best = k;
                    }
                }
            }
        }
        if (best_d2 <= sq(ring * BUCKET)) {
            break;
        }
    }
    return best;
}

void TerrainFilter::move(real dt, const real vel[2], const real vel_cov[2][2])
{
    static const real VEL_TAU = 40.0f;
    const real keep = std::exp(-dt / VEL_TAU), jitter = 0.03f * root(dt);
    real l[3];
    cholesky2(vel_cov, 1 - sq(keep), l);
    for (uint16_t i = 0; i < N; i++) {
        real *x = part[i].x;
        x[0] += (vel[0] + x[2]) * dt + jitter * rng.normal();
        x[1] += (vel[1] + x[3]) * dt + jitter * rng.normal();
        const real a = rng.normal(), b = rng.normal();
        x[2] = keep * x[2] + l[0] * a;
        x[3] = keep * x[3] + l[1] * a + l[2] * b;
    }
}

void TerrainFilter::resample()
{
    // Systematic: one random start, then even steps through the summed weights.
    real sum = w[0];
    uint16_t j = 0;
    const real u = rng.uniform();
    for (uint16_t i = 0; i < N; i++) {
        const real at = (u + i) / N;
        while (sum < at && j < N - 1) {
            sum += w[++j];
        }
        other[i] = part[j];
    }
    Particle *swap = part;
    part = other;
    other = swap;
    for (uint16_t i = 0; i < N; i++) {
        w[i] = 1.0f / N;
    }
}

void TerrainFilter::match(real h, const real vel[2])
{
    const real R = cfg->pad_radius, var = sq(0.02f) + offset_var, gain = offset_var / (offset_var + sq(0.06f));
    real seen = 0, seen_like = 0;
    for (uint16_t i = 0; i < N; i++) {
        real *x = part[i].x;
        const real ax = x[0] - vel[0] * LAG, ay = x[1] - vel[1] * LAG, out = norm(ax, ay);
        const int32_t j = nearest(ax, ay);
        real lo = 0, hi = 0, known = 0;
        if (j >= 0) {
            lo = crumbs[j].lo;
            hi = crumbs[j].hi;
            // shortcut: terrain is taken to look the same up to about 6 m beside the trail. Narrow for cluttered ground.
            known = std::exp(-sq((sq(ax - crumbs[j].x) + sq(ay - crumbs[j].y)) / 36));
        }
        if (cfg->pad && out < R + 1.1f) {
            lo = out < R - 0.03f ? 0 : floor_h;
            hi = out < R + 0.03f ? 0 : floor_h;
        }
        const real r = h - x[4], over = r - hi, under = lo - r;
        const real miss = under > 0 ? under : over > 0 ? over : 0;
        const real like = 0.05f + 0.95f * std::exp(-0.5f * sq(miss) / var);
        if (j >= 0 && miss < 0.08f) {
            x[4] += gain * (r > hi ? miss : -miss);
        }
        seen += w[i] * known;
        seen_like += w[i] * known * like;
        other[i].x[0] = known;
        other[i].x[1] = like;
    }
    offset_var = (1 - gain) * offset_var + 1e-8f;
    // Off the trail the map is silent, so those particles score the average and are neither favoured nor punished.
    const real neutral = seen_like / (seen > 1e-9f ? seen : 1e-9f);
    real total = 0, squares = 0;
    for (uint16_t i = 0; i < N; i++) {
        const real known = other[i].x[0];
        w[i] *= root(known * other[i].x[1] + (1 - known) * neutral);
        total += w[i];
    }
    if (!(total > 1e-20f)) {
        for (uint16_t i = 0; i < N; i++) {
            w[i] = 1.0f / N;
        }
        return;
    }
    for (uint16_t i = 0; i < N; i++) {
        w[i] /= total;
        squares += sq(w[i]);
    }
    if (1 / squares < N / 2) {
        resample();
        for (uint16_t i = 0; i < N; i++) {
            real *x = part[i].x;
            x[0] += 0.03f * rng.normal();
            x[1] += 0.03f * rng.normal();
            x[2] += 0.004f * rng.normal();
            x[3] += 0.004f * rng.normal();
            x[4] += 0.001f * rng.normal();
        }
    }
}

void TerrainFilter::edge(real step)
{
    offset_var += sq(0.005f + 0.06f * std::fabs(step));
}

void TerrainFilter::touch_pad(const real vel[2], real ago)
{
    resample();
    const real R = cfg->pad_radius, speed = norm(vel[0], vel[1]), ux = vel[0] / speed, uy = vel[1] / speed;
    for (uint16_t i = 0; i < N; i++) {
        real *x = part[i].x;
        const real side = R * (2 * rng.uniform() - 1), half = root(sq(R) - sq(side));
        x[0] = -side * uy - half * ux + vel[0] * ago + 0.03f * rng.normal();
        x[1] = side * ux - half * uy + vel[1] * ago + 0.03f * rng.normal();
        x[4] = offset + 0.01f * rng.normal();
    }
}

void TerrainFilter::gaussian(real mean[4], real cov[4][4])
{
    memset(mean, 0, 4 * sizeof(real));
    memset(cov, 0, 16 * sizeof(real));
    offset = 0;
    for (uint16_t i = 0; i < N; i++) {
        for (uint8_t a = 0; a < 4; a++) {
            mean[a] += w[i] * part[i].x[a];
        }
        offset += w[i] * part[i].x[4];
    }
    for (uint16_t i = 0; i < N; i++) {
        real d[4];
        for (uint8_t a = 0; a < 4; a++) {
            d[a] = part[i].x[a] - mean[a];
            for (uint8_t b = 0; b <= a; b++) {
                cov[a][b] += w[i] * d[a] * d[b];
            }
        }
    }
    for (uint8_t a = 0; a < 4; a++) {
        for (uint8_t b = 0; b < a; b++) {
            cov[b][a] = cov[a][b];
        }
    }
}

// ---- navigator ---------------------------------------------------------------------------------------------------

bool Core::init(const Config &c)
{
    cfg.max_crumbs = c.max_crumbs;
    trail = (Crumb *)calloc(c.max_crumbs, sizeof(Crumb));
    if (!trail || c.max_crumbs < 2 || !pf.allocate(c.max_crumbs)) {
        return false;
    }
    reset(c);
    return true;
}

void Core::reset(const Config &c)
{
    const uint16_t room = cfg.max_crumbs;
    cfg = c;
    cfg.max_crumbs = room;
    ekf.init(cfg.drag);
    alt.init(cfg.rest_height, cfg.tof_offset);
    planner.init();
    n_trail = n_gps = goal_i = 0;
    leg_i = lines = 0;
    have_pf = mapping = trail_full = have_aim = searched = have_gyro = false;
    t = rise = rise_t = pf_dt = search_start = 0;
    ratio = 1;
    climb = yaw_rate = roll = pitch = gyro_bias[0] = gyro_bias[1] = 0;
    for (uint8_t i = 0; i < 2; i++) {
        want[i] = pos[i] = vel[i] = drift[i] = pf_travel[i] = last_match[i] = gps0[i] = target[i] = 0;
        pos_cov[i][0] = pos_cov[i][1] = 0;
        pos_cov[i][i] = 1;
    }
    landed_on = LandedOn::NONE;
    go(State::ALIGN);
}

void Core::air(real out[2]) const
{
    for (uint8_t i = 0; i < 2; i++) {
        out[i] = ekf.x[ekf.V + i] - ekf.x[ekf.W + i] - ekf.x[ekf.U + i];
    }
}

void Core::wind(real out[2]) const
{
    real a[2];
    air(a);
    for (uint8_t i = 0; i < 2; i++) {
        out[i] = have_pf ? vel[i] - a[i] - ekf.x[ekf.U + i] : ekf.x[ekf.W + i];
    }
}

void Core::take_gaussian()
{
    real mean[4], cov[4][4];
    pf.gaussian(mean, cov);
    for (uint8_t i = 0; i < 2; i++) {
        pos[i] = mean[i];
        drift[i] = mean[2 + i];
        pos_cov[i][0] = cov[i][0];
        pos_cov[i][1] = cov[i][1];
    }
}

real Core::estimate(const Sample &s)
{
    static const real TILT_TO_BIAS = 0.05f;     // 1/s
    have_gyro = s.have_gyro;
    if (have_pf && have_gyro) {
        // An autopilot that lost GPS takes every acceleration for tilt, so carry on from its last good attitude.
        const real sr = std::sin(roll), cr = std::cos(roll), turn = s.gyro[1] * sr + s.gyro[2] * cr;
        const real pitch_rate = s.gyro[1] * cr - s.gyro[2] * sr;
        roll += (s.gyro[0] - gyro_bias[0] + std::tan(pitch) * turn) * s.dt;
        pitch += (pitch_rate - gyro_bias[1]) * s.dt;
    } else {
        roll = s.roll;
        pitch = s.pitch;
    }
    const real cr = std::cos(roll), sr = std::sin(roll), cp = std::cos(pitch), sp = std::sin(pitch);
    const real level[3] = {cp * s.f[0] + sp * sr * s.f[1] + sp * cr * s.f[2],
                           cr * s.f[1] - sr * s.f[2],
                           -sp * s.f[0] + cp * sr * s.f[1] + cp * cr * s.f[2]};
    if (state == State::ALIGN) {
        alt.rest(s.dt, level[2]);
        if (s.gps_new) {
            // A running mean over at most the last 40 fixes, 8 s at 5 Hz, because GPS wanders while it waits.
            n_gps += n_gps < 40 ? 1 : 0;
            gps0[0] += (s.gps_pos[0] - gps0[0]) / n_gps;
            gps0[1] += (s.gps_pos[1] - gps0[1]) / n_gps;
        }
        return 0;
    }
    real nearest_ir = s.ir[0];
    for (uint8_t i = 1; i < 5; i++) {
        nearest_ir = s.ir[i] < nearest_ir ? s.ir[i] : nearest_ir;
    }
    const bool clear = nearest_ir > Planner::WARN && planner.state != Planner::SIDESTEP && planner.state != Planner::PASS;
    const real step = alt.step(s.dt, level[2], s.tof, cp * cr, clear);
    if (s.rotor_ratio > 0) {
        ratio += 0.02f * (s.rotor_ratio - ratio);
    }
    if (!have_pf) {
        ekf.predict(s.dt, level, s.yaw, nullptr);
        ekf.update_drag(s.f, s.yaw, ratio);
        if (s.gps_new && !ekf.gps_lost) {
            if (mapping) {
                ekf.learn_gust(0.2f, s.f, s.yaw, ratio, s.gps_vel);
            }
            const real rel[2] = {s.gps_pos[0] - gps0[0], s.gps_pos[1] - gps0[1]};
            ekf.update_gps(rel, s.gps_vel);
        }
        for (uint8_t i = 0; i < 2; i++) {
            pos[i] = ekf.x[ekf.P + i];
            vel[i] = ekf.x[ekf.V + i];
            pos_cov[i][0] = ekf.cov[i][0];
            pos_cov[i][1] = ekf.cov[i][1];
        }
        return step;
    }

    // What the wind was here on the way out, averaged over 5 m of trail
    real map[2] = {ekf.x[ekf.W], ekf.x[ekf.W + 1]};
    const int32_t near = pf.nearest(pos[0], pos[1]);
    if (near >= 0) {
        const int32_t from = near > 25 ? near - 25 : 0, to = near + 26 < n_trail ? near + 26 : n_trail;
        map[0] = map[1] = 0;
        for (int32_t i = from; i < to; i++) {
            map[0] += trail[i].wind[0] / (to - from);
            map[1] += trail[i].wind[1] / (to - from);
        }
    }
    models.step(s.dt, level, s.f, s.yaw, ratio, map, ekf);
    if (have_gyro) {
        real tilt[2];
        models.remove_tilt(ekf, tilt);
        pitch -= tilt[0] / G;
        roll += tilt[1] / G;
        gyro_bias[1] += TILT_TO_BIAS * tilt[0] / G;
        gyro_bias[0] -= TILT_TO_BIAS * tilt[1] / G;
    }
    const real *v = &ekf.x[ekf.V];
    const real v_cov[2][2] = {{ekf.cov[ekf.V][ekf.V], ekf.cov[ekf.V][ekf.V + 1]}, {ekf.cov[ekf.V + 1][ekf.V], ekf.cov[ekf.V + 1][ekf.V + 1]}};
    if (step < 0 || step > 0) {
        pf.edge(step);
    }
    for (uint8_t i = 0; i < 2; i++) {
        pos[i] += (v[i] + drift[i]) * s.dt;
        pf_travel[i] += v[i] * s.dt;
    }
    pf_dt += s.dt;
    if (pf_dt > 0.095f) {               // particles at 10 Hz, dead reckoning between
        const real mean_v[2] = {pf_travel[0] / pf_dt, pf_travel[1] / pf_dt};
        pf.move(pf_dt, mean_v, v_cov);
        pf_dt = pf_travel[0] = pf_travel[1] = 0;
        if (norm(pos[0] - last_match[0], pos[1] - last_match[1]) > (state == State::CROSS ? 0.04f : 0.1f)) {
            last_match[0] = pos[0];
            last_match[1] = pos[1];
            const real now_v[2] = {v[0] + drift[0], v[1] + drift[1]};
            pf.match(alt.x[3], now_v);
        }
        take_gaussian();
    }
    vel[0] = v[0] + drift[0];
    vel[1] = v[1] + drift[1];
    return step;
}

void Core::crumb()
{
    const real at[2] = {pos[0] - vel[0] * LAG, pos[1] - vel[1] * LAG};
    if (n_trail && norm(at[0] - trail[n_trail - 1].x, at[1] - trail[n_trail - 1].y) < CRUMB) {
        return;
    }
    if (n_trail >= cfg.max_crumbs) {
        trail_full = true;
        return;
    }
    trail[n_trail++] = {at[0], at[1], alt.x[3], {ekf.x[ekf.W], ekf.x[ekf.W + 1]}, 0, 0};
}

void Core::lose_gps()
{
    if (ekf.gps_lost || state != State::MAP || n_trail < 2) {
        return;
    }
    ekf.gps_lost = true;
    ekf.tilt_noise *= have_gyro ? 5 : 1;        // a gyro's error drifts instead of fading. Flat optimum on replayed flights, 3 to 10
    models.init(ekf);
    const real v_cov[2][2] = {{ekf.cov[ekf.V][ekf.V], ekf.cov[ekf.V][ekf.V + 1]}, {ekf.cov[ekf.V + 1][ekf.V], ekf.cov[ekf.V + 1][ekf.V + 1]}};
    pf.init(cfg, pos, 0.05f, v_cov, trail, n_trail);
    have_pf = true;
    go(State::LOST);
}

bool Core::begin_return()
{
    lose_gps();
    if (!have_pf) {
        return false;
    }
    if (state == State::LOST) {
        // Join the trail where it is nearest, in case the vehicle moved on after GPS was lost.
        const int32_t near = pf.nearest(pos[0], pos[1]);
        goal_i = near >= 0 ? n_trail - 1 - near : 0;
        planner.init();
        go(State::BRAKE);
    }
    return true;
}

bool Core::follow(const Sample &s, real speed, real reach)
{
    // Goals are the crumbs, last one first.
    while (goal_i < n_trail - 1 && norm(trail[n_trail - 1 - goal_i].x - pos[0], trail[n_trail - 1 - goal_i].y - pos[1]) < reach) {
        goal_i++;
    }
    const real goal[2] = {trail[n_trail - 1 - goal_i].x, trail[n_trail - 1 - goal_i].y};
    if (norm(goal[0] - pos[0], goal[1] - pos[1]) < 0.3f) {
        return true;
    }
    const real yaw = s.yaw - ekf.x[ekf.D];
    real v;
    planner.command(pos, goal, yaw, s.ir, speed, v, yaw_rate);
    want[0] = v * std::cos(yaw);
    want[1] = v * std::sin(yaw);
    bool warn = false;
    for (uint8_t i = 0; i < 5; i++) {
        warn |= s.ir[i] < Planner::WARN;
    }
    if (warn && norm(vel[0], vel[1]) > v + 0.1f) {
        // Brake hard: the velocity loop settles too slowly to stop in the room left.
        want[0] += 1.5f * (want[0] - vel[0]);
        want[1] += 1.5f * (want[1] - vel[1]);
    }
    return false;
}

void Core::toward(const real to[2], real speed)
{
    const real dx = to[0] - pos[0], dy = to[1] - pos[1], d = norm(dx, dy), k = speed / (d > 0.1f ? d : 0.1f);
    want[0] = dx * k;
    want[1] = dy * k;
}

void Core::hold(const real to[2], real limit)
{
    want[0] = 1.2f * (to[0] - pos[0]);
    want[1] = 1.2f * (to[1] - pos[1]);
    const real size = norm(want[0], want[1]);
    if (size > limit) {
        want[0] *= limit / size;
        want[1] *= limit / size;
    }
}

void Core::step(const Sample &s)
{
    t += s.dt;
    const real step = estimate(s);
    // One tall edge can be reported in parts, and a part can look like the pad, so judge the settled total.
    real edge = 0;
    rise += step;
    if (step < 0 || step > 0) {
        rise_t = t;
    }
    if (t - rise_t > SETTLE) {
        edge = rise;
        rise = 0;
    }
    const real in_state = t - t_state, over_ground = alt.x[3] + cfg.min_agl;
    want[0] = want[1] = yaw_rate = 0;
    climb = (cfg.height > over_ground ? cfg.height : over_ground) - alt.x[0];

    real size[2], axes[2][2];
    eigen2(pos_cov, size, axes);
    if ((state == State::RETURN || state == State::SEARCH) && size[1] > sq(LOST_SIGMA)) {
        // Better down here than flown away blind; next to home the best guess of home is better still.
        const real home[2] = {0, 0};
        land(LandedOn::UNCERTAIN, state == State::RETURN ? pos : home);
    }

    switch (state) {
    case State::ALIGN:
        climb = 0;
        if (s.airborne && aligned()) {
            go(State::MAP);
        }
        break;
    case State::MAP:
        mapping |= alt.x[0] > MAP_HEIGHT;
        if (mapping) {
            crumb();
        }
        break;
    case State::LOST:
        break;
    case State::BRAKE:
        if (in_state > 1.5f) {
            go(State::RETURN);
        }
        break;
    case State::RETURN: {
        const bool done = follow(s, RETURN_SPEED, AHEAD);
        const bool near = norm(pos[0], pos[1]) < 1.5f + 3 * root(size[1]);
        if (!(cfg.pad && near && pad_edge(edge)) && done) {
            const real home[2] = {0, 0};
            if (cfg.pad) {
                search();
            } else {
                land(LandedOn::ESTIMATE, home);
            }
        }
        break;
    }
    case State::SEARCH: {
        // shortcut: sideways flight without looking, fine while obstacles stay out of the search area.
        for (uint8_t i = leg_i; i < 10; i++) {
            legs[i][0] -= vel[0] * s.dt;
            legs[i][1] -= vel[1] * s.dt;
        }
        if (leg_i < 9 && norm(legs[leg_i][0], legs[leg_i][1]) < 0.3f) {
            leg_i++;
        }
        const real d = norm(legs[leg_i][0], legs[leg_i][1]), k = SWEEP / (d > 0.1f ? d : 0.1f);
        want[0] = legs[leg_i][0] * k;
        want[1] = legs[leg_i][1] * k;
        if (!pad_edge(edge) && t - search_start > 120) {
            const real home[2] = {0, 0};
            land(LandedOn::ESTIMATE, home);
        }
        break;
    }
    case State::CROSS:                  // back and forth over the pad along the least certain axis
        if (!have_aim || norm(aim[0] - pos[0], aim[1] - pos[1]) < 0.12f) {
            const real k = (cfg.pad_radius + 0.25f) * (pos[0] * axes[1][0] + pos[1] * axes[1][1] < 0 ? 1 : -1);
            aim[0] = k * axes[1][0];
            aim[1] = k * axes[1][1];
            have_aim = true;
            lines++;
        }
        toward(aim, CROSS_SPEED);
        if (lines > CROSSINGS || in_state > 20) {
            const real home[2] = {0, 0};
            land(LandedOn::PAD, home);
        } else if (size[1] > sq(1.2f) && in_state > 3) {
            search();                   // it was some other bump
        }
        break;
    case State::LAND:
        hold(target, 0.6f);
        if (norm(pos[0] - target[0], pos[1] - target[1]) < 0.12f || in_state > 3) {
            climb = -0.6f;
        }
        if (alt.x[0] - alt.x[3] < cfg.rest_height + 0.034f || in_state > 25) {
            go(State::LANDED);
        }
        break;
    case State::LANDED:
        break;
    }
    if (state == State::LANDED) {
        want[0] = want[1] = yaw_rate = 0;
        climb = -0.3f;
    }
    climb = clip(climb, -0.6f, 0.6f);
}

void Core::search()
{
    // Pad search: ends of its back-and-forth legs, in sigmas along the least certain axis and pad radii across it.
    static const real LEGS[10][2] = {{1.3f, 0}, {-1.3f, 0}, {-1.5f, 1.2f}, {1.8f, 1.2f}, {1.8f, -1.2f},
                                     {-2.2f, -1.2f}, {-2.2f, 2.4f}, {2.5f, 2.4f}, {2.5f, -2.4f}, {-2.8f, -2.4f}};
    if (!searched) {
        searched = true;
        search_start = t;
    }
    real size[2], axes[2][2];
    eigen2(pos_cov, size, axes);
    for (uint8_t i = 0; i < 10; i++) {
        for (uint8_t a = 0; a < 2; a++) {
            legs[i][a] = LEGS[i][0] * axes[1][a] * root(size[1]) + LEGS[i][1] * axes[0][a] * cfg.pad_radius - pos[a];
        }
    }
    leg_i = 0;
    go(State::SEARCH);
}

bool Core::pad_edge(real step)
{
    const real speed = norm(vel[0], vel[1]);
    if (step <= cfg.pad_height - 0.015f || step >= cfg.pad_height + 0.025f || speed < 0.1f) {
        return false;
    }
    pf.touch_pad(vel, SETTLE + LAG);
    take_gaussian();
    // Finish this crossing first.
    aim[0] = pos[0] + 1.6f * cfg.pad_radius * vel[0] / speed;
    aim[1] = pos[1] + 1.6f * cfg.pad_radius * vel[1] / speed;
    have_aim = true;
    lines = 1;
    go(State::CROSS);
    return true;
}

void Core::land(LandedOn on, const real to[2])
{
    landed_on = on;
    target[0] = to[0];
    target[1] = to[1];
    go(State::LAND);
}

}  // namespace hawk
