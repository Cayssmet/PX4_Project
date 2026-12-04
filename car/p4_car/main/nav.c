/**
 * @file    nav.c
 * @brief   A* 路径规划 + 位姿推算 + 「转向/直行」序列执行
 *
 * 整体思路：
 *   1. 把场地离散成 1dm 网格，节点 (i,j) 就是场地坐标 (i,j) dm
 *   2. A* 在网格上找一条最短可行路径（8 邻域，禁止贴角穿缝）
 *   3. 用「视线拉直」把锯齿状的网格路径简化成少量航点
 *   4. 每个航点执行「先原地转到朝向，再直行过去」
 *
 * 为什么用「转向 + 直行」而不是圆弧：
 *   这台车的原地转向靠陀螺仪闭环，实测 90° 能精确到 ±1°；
 *   而边走边转（圆弧）既难精确控制终点姿态，又容易压到街区边线。
 */
#include "nav.h"
#include "nav_map.h"
#include "car_board.h"
#include "car_task.h"
#include "motion.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "nav";

#define PI_F            3.14159265f
#define DEG2RAD(d)      ((d) * PI_F / 180.0f)
#define RAD2DEG(r)      ((r) * 180.0f / PI_F)
#define SQRT2           1.41421356f

#define MAX_WAYPOINTS   64

/* ------------------------------------------------------------------------ */
/* 位姿推算                                                                  */
/* ------------------------------------------------------------------------ */

static nav_pose_t s_pose;
static bool       s_pose_inited = false;
static float      s_prev_dist_mm = 0.0f;
static float      s_prev_head_raw = 0.0f;
static float      s_raw_head = 0.0f;
static float      s_head_ref = 0.0f;      /* 陀螺仪原始航向 -> 场地航向 的偏移 */
static volatile bool s_abort = false;

static inline float wrap180(float a)
{
    while (a > 180.0f)   a -= 360.0f;
    while (a < -180.0f)  a += 360.0f;
    return a;
}

void nav_reset_pose(float x_dm, float y_dm, float heading_deg)
{
    s_pose.x_dm        = x_dm;
    s_pose.y_dm        = y_dm;
    s_pose.heading_deg = heading_deg;
    s_head_ref         = s_raw_head - heading_deg;   /* 保持场地航向连续 */
}

void nav_get_pose(nav_pose_t *out)
{
    if (out) {
        *out = s_pose;
    }
}

/* ------------------------------------------------------------------------ */
/* 当前执行中的路径（给屏幕画航线）                                          */
/* ------------------------------------------------------------------------ */
/* 写入方只有导航任务本身，读取方是屏幕任务；用 s_path_n 做"有没有路径"的开关，
 * 先写坐标再写长度，读者看到 0 就当没有，不会画到半截数据。 */
static float         s_path[MAX_WAYPOINTS * 2];
static volatile int  s_path_n = 0;

static void path_publish(const float *pts, int n)
{
    if (n > MAX_WAYPOINTS) {
        n = MAX_WAYPOINTS;
    }
    for (int i = 0; i < n * 2; i++) {
        s_path[i] = pts[i];
    }
    s_path_n = n;
}

int nav_get_path(float *out_pts, int max_pts)
{
    if (out_pts == NULL || max_pts <= 0) {
        return 0;
    }
    const int n = s_path_n;
    const int m = (n > max_pts) ? max_pts : n;
    for (int i = 0; i < m * 2; i++) {
        out_pts[i] = s_path[i];
    }
    return m;
}

void nav_update(float dist_mm, float heading_deg)
{
    s_raw_head = heading_deg;

    if (!s_pose_inited) {
        /* 第一次调用只记录基准，不推进位姿 */
        s_prev_dist_mm  = dist_mm;
        s_prev_head_raw = heading_deg;
        s_pose_inited   = true;
        return;
    }

    const float dd = (dist_mm - s_prev_dist_mm) / 100.0f;   /* mm -> dm */

    /* 用「上一周期航向」和「本周期航向」的中点做积分，比只用本周期准 */
    const float h0 = s_prev_head_raw - s_head_ref;
    const float h1 = heading_deg - s_head_ref;
    const float h_mid = h0 + 0.5f * wrap180(h1 - h0);

    s_pose.x_dm        += dd * cosf(DEG2RAD(h_mid));
    s_pose.y_dm        += dd * sinf(DEG2RAD(h_mid));
    s_pose.heading_deg  = h1;

    s_prev_dist_mm  = dist_mm;
    s_prev_head_raw = heading_deg;
}

/* ------------------------------------------------------------------------ */
/* A*                                                                        */
/* ------------------------------------------------------------------------ */

#define N_NODES   (NAV_GRID_NX * NAV_GRID_NY)

static float   s_g[N_NODES];
static float   s_f[N_NODES];
static int16_t s_parent[N_NODES];
static uint8_t s_state[N_NODES];          /* 0=未访问 1=开启 2=关闭 */
static int16_t s_heap[N_NODES];
static int16_t s_heap_pos[N_NODES];       /* 节点在堆里的下标，-1 = 不在堆里 */
static int     s_heap_n = 0;

static inline int node_id(int i, int j) { return i * NAV_GRID_NY + j; }
static inline int node_i(int id)        { return id / NAV_GRID_NY; }
static inline int node_j(int id)        { return id % NAV_GRID_NY; }

static inline bool node_free(int i, int j)
{
    if (i < 0 || i >= NAV_GRID_NX || j < 0 || j >= NAV_GRID_NY) {
        return false;
    }
    return nav_map_point_free((float)i, (float)j);
}

/* ---- 二叉堆 ---- */

static void heap_swap(int a, int b)
{
    const int16_t ta = s_heap[a];
    s_heap[a] = s_heap[b];
    s_heap[b] = ta;
    s_heap_pos[s_heap[a]] = (int16_t)a;
    s_heap_pos[s_heap[b]] = (int16_t)b;
}

static void heap_push(int16_t id)
{
    int i = s_heap_n++;
    s_heap[i] = id;
    s_heap_pos[id] = (int16_t)i;

    while (i > 0) {
        const int p = (i - 1) / 2;
        if (s_f[s_heap[p]] <= s_f[s_heap[i]]) {
            break;
        }
        heap_swap(p, i);
        i = p;
    }
}

static int16_t heap_pop(void)
{
    const int16_t top = s_heap[0];
    s_heap_pos[top] = -1;
    s_heap_n--;

    if (s_heap_n > 0) {
        s_heap[0] = s_heap[s_heap_n];
        s_heap_pos[s_heap[0]] = 0;

        int i = 0;
        for (;;) {
            const int l = 2 * i + 1;
            const int r = l + 1;
            int m = i;

            if (l < s_heap_n && s_f[s_heap[l]] < s_f[s_heap[m]]) m = l;
            if (r < s_heap_n && s_f[s_heap[r]] < s_f[s_heap[m]]) m = r;
            if (m == i) break;

            heap_swap(i, m);
            i = m;
        }
    }
    return top;
}

/** 八方向距离（octile），比欧氏距离更贴合 8 邻域的 A* */
static float heuristic(int i0, int j0, int i1, int j1)
{
    const float dx = (float)abs(i1 - i0);
    const float dy = (float)abs(j1 - j0);
    const float mn = (dx < dy) ? dx : dy;
    const float mx = (dx < dy) ? dy : dx;
    return (mx - mn) + SQRT2 * mn;
}

/**
 * @brief A* 搜索
 * @return 路径节点数（含起点），0 = 不可达
 */
static int astar(int si, int sj, int gi, int gj, int16_t *out, int max_out)
{
    if (!node_free(si, sj) || !node_free(gi, gj)) {
        return 0;
    }

    for (int k = 0; k < N_NODES; k++) {
        s_g[k] = 1e30f;
        s_f[k] = 1e30f;
        s_parent[k] = -1;
        s_state[k] = 0;
        s_heap_pos[k] = -1;
    }
    s_heap_n = 0;

    const int sid = node_id(si, sj);
    const int gid = node_id(gi, gj);

    s_g[sid] = 0.0f;
    s_f[sid] = heuristic(si, sj, gi, gj);
    s_state[sid] = 1;
    heap_push((int16_t)sid);

    while (s_heap_n > 0) {
        const int16_t cur = heap_pop();

        if (cur == gid) {
            break;
        }
        s_state[cur] = 2;

        const int ci = node_i(cur);
        const int cj = node_j(cur);

        for (int di = -1; di <= 1; di++) {
            for (int dj = -1; dj <= 1; dj++) {
                if (di == 0 && dj == 0) {
                    continue;
                }

                const int ni = ci + di;
                const int nj = cj + dj;

                if (!node_free(ni, nj)) {
                    continue;
                }

                /* 斜着走时，两个直角邻域也必须空，避免「贴角穿缝」 */
                if (di != 0 && dj != 0) {
                    if (!node_free(ci + di, cj) || !node_free(ci, cj + dj)) {
                        continue;
                    }
                }

                const int nid = node_id(ni, nj);
                if (s_state[nid] == 2) {
                    continue;
                }

                const float step = (di != 0 && dj != 0) ? SQRT2 : 1.0f;
                const float ng = s_g[cur] + step;

                if (ng < s_g[nid] - 1e-4f) {
                    s_g[nid] = ng;
                    s_f[nid] = ng + heuristic(ni, nj, gi, gj);
                    s_parent[nid] = cur;

                    if (s_state[nid] == 1) {
                        /* 已在堆里：f 变了，向上调整位置 */
                        const int p = s_heap_pos[nid];
                        if (p >= 0) {
                            int i2 = p;
                            while (i2 > 0) {
                                const int pp = (i2 - 1) / 2;
                                if (s_f[s_heap[pp]] <= s_f[s_heap[i2]]) break;
                                heap_swap(pp, i2);
                                i2 = pp;
                            }
                        }
                    } else {
                        s_state[nid] = 1;
                        heap_push((int16_t)nid);
                    }
                }
            }
        }
    }

    if (s_parent[gid] < 0 && gid != sid) {
        return 0;
    }

    /* 回溯 */
    int cnt = 0;
    int16_t cur = gid;
    while (cur >= 0 && cnt < max_out) {
        out[cnt++] = cur;
        if (cur == sid) {
            break;
        }
        cur = s_parent[cur];
    }

    /* 反转成 起点->终点 */
    for (int a = 0, b = cnt - 1; a < b; a++, b--) {
        const int16_t t = out[a];
        out[a] = out[b];
        out[b] = t;
    }
    return cnt;
}

/* ------------------------------------------------------------------------ */
/* 路径规划 + 拉直                                                           */
/* ------------------------------------------------------------------------ */

static float path_len_dm(const float *pts, int n)
{
    float total = 0.0f;
    for (int i = 1; i < n; i++) {
        const float dx = pts[2 * i]     - pts[2 * i - 2];
        const float dy = pts[2 * i + 1] - pts[2 * i - 1];
        total += sqrtf(dx * dx + dy * dy);
    }
    return total;
}

/** 找离 (i,j) 最近的空闲网格节点。
 *
 * 必须做这一步：连续坐标四舍五入到整数网格后，可能正好落进膨胀区
 * （比如停车点 y=8.7 取整成 9，而 y=9 已经在街区膨胀范围内）。
 * 直接判失败会让「看起来明明有路」的情况规划不出来。 */
static bool nearest_free_node(int *i, int *j)
{
    if (node_free(*i, *j)) {
        return true;
    }

    for (int r = 1; r <= 8; r++) {
        for (int di = -r; di <= r; di++) {
            for (int dj = -r; dj <= r; dj++) {
                if (abs(di) != r && abs(dj) != r) {
                    continue;               /* 只看这一圈 */
                }
                if (node_free(*i + di, *j + dj)) {
                    *i += di;
                    *j += dj;
                    return true;
                }
            }
        }
    }
    return false;
}

int nav_plan(float x0_dm, float y0_dm, float x1_dm, float y1_dm,
             float *out_pts, int max_pts)
{
    if (out_pts == NULL || max_pts < 2) {
        return 0;
    }
    if (max_pts > MAX_WAYPOINTS) {
        max_pts = MAX_WAYPOINTS;        /* 内部临时数组按 MAX_WAYPOINTS 开，不能超 */
    }

    /* 起终点取最近的自由网格节点 */
    int si = (int)lroundf(x0_dm);
    int sj = (int)lroundf(y0_dm);
    int gi = (int)lroundf(x1_dm);
    int gj = (int)lroundf(y1_dm);

    si = (si < 0) ? 0 : (si > NAV_GRID_NX - 1 ? NAV_GRID_NX - 1 : si);
    sj = (sj < 0) ? 0 : (sj > NAV_GRID_NY - 1 ? NAV_GRID_NY - 1 : sj);
    gi = (gi < 0) ? 0 : (gi > NAV_GRID_NX - 1 ? NAV_GRID_NX - 1 : gi);
    gj = (gj < 0) ? 0 : (gj > NAV_GRID_NY - 1 ? NAV_GRID_NY - 1 : gj);

    if (!nearest_free_node(&si, &sj) || !nearest_free_node(&gi, &gj)) {
        return 0;
    }

    static int16_t raw[N_NODES];
    const int n_raw = astar(si, sj, gi, gj, raw, N_NODES);
    if (n_raw <= 0) {
        return 0;
    }

    /* 拉直：从当前点尽量往后跳，直到不能直连为止 */
    static float tmp[MAX_WAYPOINTS * 2];
    int n_tmp = 0;

    tmp[0] = (float)si;
    tmp[1] = (float)sj;
    n_tmp = 1;

    int i = 0;
    while (i < n_raw - 1) {
        int best = i + 1;
        for (int j = n_raw - 1; j > i; j--) {
            const float ax = (float)node_i(raw[i]);
            const float ay = (float)node_j(raw[i]);
            const float bx = (float)node_i(raw[j]);
            const float by = (float)node_j(raw[j]);

            if (nav_map_segment_free(ax, ay, bx, by)) {
                best = j;
                break;
            }
        }
        if (n_tmp < max_pts) {
            tmp[2 * n_tmp]     = (float)node_i(raw[best]);
            tmp[2 * n_tmp + 1] = (float)node_j(raw[best]);
            n_tmp++;
        }
        i = best;
    }

    /* 补上精确终点（网格取整会差最多 0.5dm） */
    if (n_tmp < max_pts) {
        const float lx = tmp[2 * (n_tmp - 1)];
        const float ly = tmp[2 * (n_tmp - 1) + 1];
        const float gap = hypotf(x1_dm - lx, y1_dm - ly);

        if (gap > 0.05f && nav_map_segment_free(lx, ly, x1_dm, y1_dm)) {
            tmp[2 * n_tmp]     = x1_dm;
            tmp[2 * n_tmp + 1] = y1_dm;
            n_tmp++;
        }
    }

    if (n_tmp > max_pts) {
        n_tmp = max_pts;
    }
    memcpy(out_pts, tmp, sizeof(float) * 2 * n_tmp);
    return n_tmp;
}

/* ------------------------------------------------------------------------ */
/* 执行                                                                      */
/* ------------------------------------------------------------------------ */

static bool wait_motion_done(uint32_t timeout_ms)
{
    const TickType_t t0 = xTaskGetTickCount();

    while (car_motion_busy()) {
        if (s_abort) {
            car_abort_motion();
            return false;
        }
        if ((uint32_t)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS) > timeout_ms) {
            ESP_LOGW(TAG, "动作超时");
            car_abort_motion();
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return car_get_motion_state() == MOTION_DONE;
}

/** 原地转到某个绝对航向（场地坐标下的朝向） */
static esp_err_t turn_to_heading(float target_deg)
{
    const float delta = wrap180(target_deg - s_pose.heading_deg);

    if (fabsf(delta) < NAV_TURN_TOL_DEG) {
        return ESP_OK;
    }

    ESP_LOGI(TAG, "  转向 %+0.1f 度（当前 %+0.1f -> 目标 %+0.1f）",
             (double)delta, (double)s_pose.heading_deg, (double)target_deg);

    if (car_post_turn_deg(delta, NAV_TURN_SPEED_PCT) != ESP_OK) {
        ESP_LOGE(TAG, "  转向指令下发失败");
        return ESP_FAIL;
    }
    return wait_motion_done(30000) ? ESP_OK : ESP_FAIL;
}

/** 沿当前朝向直行 dist_dm */
static esp_err_t drive_forward(float dist_dm)
{
    if (fabsf(dist_dm) < NAV_MIN_MOVE_DM) {
        return ESP_OK;
    }

    ESP_LOGI(TAG, "  直行 %+0.2f dm", (double)dist_dm);

    if (car_post_move_mm(dist_dm * 100.0f, NAV_MOVE_SPEED_PCT) != ESP_OK) {
        ESP_LOGE(TAG, "  直行指令下发失败");
        return ESP_FAIL;
    }

    const uint32_t tmo = (uint32_t)(fabsf(dist_dm) * 1000.0f) + 15000u;  /* 保守估计 */
    return wait_motion_done(tmo) ? ESP_OK : ESP_FAIL;
}

/** 依次走完所有航点（每段都基于**当前实际位姿**重新算朝向，可自动纠偏） */
static esp_err_t follow_path(const float *pts, int n)
{
    for (int i = 1; i < n; i++) {
        if (s_abort) {
            return ESP_FAIL;
        }

        const float dx = pts[2 * i]     - s_pose.x_dm;
        const float dy = pts[2 * i + 1] - s_pose.y_dm;
        const float dist = sqrtf(dx * dx + dy * dy);

        if (dist < NAV_MIN_MOVE_DM) {
            continue;
        }

        const float bearing = RAD2DEG(atan2f(dy, dx));

        if (turn_to_heading(bearing) != ESP_OK) {
            return ESP_FAIL;
        }
        if (drive_forward(dist) != ESP_OK) {
            return ESP_FAIL;
        }
    }
    return ESP_OK;
}

esp_err_t nav_goto(float x_dm, float y_dm)
{
    static float pts[MAX_WAYPOINTS * 2];

    s_abort = false;

    const int n = nav_plan(s_pose.x_dm, s_pose.y_dm, x_dm, y_dm, pts, MAX_WAYPOINTS);
    if (n <= 0) {
        ESP_LOGE(TAG, "规划失败：(%0.1f,%0.1f) -> (%0.1f,%0.1f) 不可达",
                 (double)s_pose.x_dm, (double)s_pose.y_dm, (double)x_dm, (double)y_dm);
        return ESP_ERR_NOT_FOUND;
    }

    ESP_LOGI(TAG, "规划路线 %0.1f,%0.1f -> %0.1f,%0.1f：%d 个航点，全长 %.1f dm",
             (double)s_pose.x_dm, (double)s_pose.y_dm, (double)x_dm, (double)y_dm,
             n, (double)path_len_dm(pts, n));

    for (int i = 0; i < n; i++) {
        ESP_LOGI(TAG, "   航点 %d: (%0.1f, %0.1f)",
                 i, (double)pts[2 * i], (double)pts[2 * i + 1]);
    }

    path_publish(pts, n);

    const esp_err_t err = follow_path(pts, n);
    s_path_n = 0;
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "到达 (%0.2f, %0.2f)，航向 %+0.1f 度",
                 (double)s_pose.x_dm, (double)s_pose.y_dm, (double)s_pose.heading_deg);
    }
    return err;
}

esp_err_t nav_approach_and_aim(float fire_x_dm, float fire_y_dm, float *out_dist_dm)
{
    /* ---- 1) 绕火源一圈，找离火源最近的合法停车点 ---- */
    #define CAND_MAX 32
    static float cand_x[CAND_MAX];
    static float cand_y[CAND_MAX];
    static float cand_score[CAND_MAX];
    int n_cand = 0;

    for (int d = 0; d < CAND_MAX; d++) {
        const float ang = (float)d * (360.0f / (float)CAND_MAX);

        /* 从火源往这个方向逐步外移，第一个合法点就是该方向上的最近点 */
        for (float r = 0.1f; r <= 8.0f; r += 0.1f) {
            const float px = fire_x_dm + r * cosf(DEG2RAD(ang));
            const float py = fire_y_dm + r * sinf(DEG2RAD(ang));

            if (!nav_map_point_free(px, py)) {
                continue;
            }

            const float dx = px - s_pose.x_dm;
            const float dy = py - s_pose.y_dm;

            cand_x[n_cand]     = px;
            cand_y[n_cand]     = py;
            cand_score[n_cand] = sqrtf(dx * dx + dy * dy);   /* 先用直线距离粗排 */
            n_cand++;
            break;
        }
    }

    if (n_cand == 0) {
        ESP_LOGE(TAG, "火源 (%0.1f,%0.1f) 周围找不到合法停车点",
                 (double)fire_x_dm, (double)fire_y_dm);
        return ESP_ERR_NOT_FOUND;
    }

    /* ---- 2) 粗排后取前几个真正跑 A*，选路径最短的 ---- */
    for (int a = 0; a < n_cand - 1; a++) {
        for (int b = a + 1; b < n_cand; b++) {
            if (cand_score[b] < cand_score[a]) {
                const float tx = cand_x[a]; cand_x[a] = cand_x[b]; cand_x[b] = tx;
                const float ty = cand_y[a]; cand_y[a] = cand_y[b]; cand_y[b] = ty;
                const float ts = cand_score[a]; cand_score[a] = cand_score[b]; cand_score[b] = ts;
            }
        }
    }

    static float pts[MAX_WAYPOINTS * 2];
    static float best_pts[MAX_WAYPOINTS * 2];
    int   best_n = 0;
    float best_len = 1e30f;
    int   best_idx = -1;

    const int try_n = (n_cand < 6) ? n_cand : 6;

    for (int k = 0; k < try_n; k++) {
        const int n = nav_plan(s_pose.x_dm, s_pose.y_dm, cand_x[k], cand_y[k],
                               pts, MAX_WAYPOINTS);
        if (n <= 0) {
            continue;
        }
        const float len = path_len_dm(pts, n);
        if (len < best_len) {
            best_len = len;
            best_n   = n;
            best_idx = k;
            memcpy(best_pts, pts, sizeof(float) * 2 * n);
        }
    }

    if (best_idx < 0) {
        ESP_LOGE(TAG, "火源周围没有可达的停车点");
        return ESP_ERR_NOT_FOUND;
    }

    const float stop_x = best_pts[2 * (best_n - 1)];
    const float stop_y = best_pts[2 * (best_n - 1) + 1];
    const float dist_to_fire = hypotf(fire_x_dm - stop_x, fire_y_dm - stop_y);

    ESP_LOGI(TAG, "火源 (%0.1f,%0.1f) -> 停车点 (%0.2f,%0.2f)，距离 %0.2f dm，路径 %0.1f dm",
             (double)fire_x_dm, (double)fire_y_dm,
             (double)stop_x, (double)stop_y,
             (double)dist_to_fire, (double)best_len);

    if (out_dist_dm) {
        *out_dist_dm = dist_to_fire;
    }

    if (dist_to_fire > NAV_APPROACH_MAX_DM) {
        ESP_LOGW(TAG, "停车点到火源 %0.2f dm，超过 %0.1f dm 要求 —— 火源太靠街区内部",
                 (double)dist_to_fire, (double)NAV_APPROACH_MAX_DM);
    }

    /* ---- 3) 走过去 ---- */
    s_abort = false;
    path_publish(best_pts, best_n);
    const esp_err_t walk_err = follow_path(best_pts, best_n);
    s_path_n = 0;
    if (walk_err != ESP_OK) {
        return ESP_FAIL;
    }

    /* ---- 4) 车头对准火源（激光笔朝前，转过去就是一束光打在火源上）---- */
    const float dx = fire_x_dm - s_pose.x_dm;
    const float dy = fire_y_dm - s_pose.y_dm;
    const float bearing = RAD2DEG(atan2f(dy, dx));

    ESP_LOGI(TAG, "对准火源：目标航向 %+0.1f 度（当前 %+0.1f）",
             (double)bearing, (double)s_pose.heading_deg);

    return turn_to_heading(bearing);
}

esp_err_t nav_return_home(void)
{
    return nav_goto(NAV_START_X_DM, NAV_START_Y_DM);
}

void nav_abort(void)
{
    s_abort = true;
    s_path_n = 0;
    car_abort_motion();
}

void nav_init(void)
{
    nav_map_init();

    s_pose_inited   = false;
    s_prev_dist_mm  = 0.0f;
    s_prev_head_raw = 0.0f;
    s_raw_head      = 0.0f;
    s_head_ref      = 0.0f;
    s_abort         = false;

    nav_reset_pose(NAV_START_X_DM, NAV_START_Y_DM, NAV_START_HEADING_DEG);

    /* 清掉可能残留的急停闭锁：上一轮如果触发过堵转/反向保护，这里不解锁的话
     * 后面所有指令都会下发失败，表现为「车一动不动」。 */
    car_emergency_clear();

    ESP_LOGI(TAG, "地图就绪：%0.0f x %0.0f dm，膨胀半径 %0.2f dm，起点 (%0.1f,%0.1f) 航向 %0.0f 度",
             (double)NAV_FIELD_W_DM, (double)NAV_FIELD_H_DM,
             (double)nav_map_inflate_dm(),
             (double)NAV_START_X_DM, (double)NAV_START_Y_DM,
             (double)NAV_START_HEADING_DEG);
}
