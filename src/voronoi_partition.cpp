#include "multi_explore_mapping/voronoi_partition.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace voronoi {

namespace {

struct QNode {
    float dist;
    int idx;
};
struct QNodeGreater {
    bool operator()(const QNode& a, const QNode& b) const { return a.dist > b.dist; }
};

// Single-source Dijkstra distance field over 8-connected free cells.
// Returns width*height floats; unreachable cells are +inf.
std::vector<float> dijkstra_from(
    const nav_msgs::msg::OccupancyGrid& map,
    int src_x, int src_y,
    int8_t obstacle_threshold)
{
    const int W = static_cast<int>(map.info.width);
    const int H = static_cast<int>(map.info.height);
    const float res = map.info.resolution;
    std::vector<float> dist(static_cast<size_t>(W) * static_cast<size_t>(H),
                            std::numeric_limits<float>::infinity());
    if (W <= 0 || H <= 0) return dist;

    auto passable = [&](int x, int y) {
        if (x < 0 || x >= W || y < 0 || y >= H) return false;
        const int8_t v = map.data[static_cast<size_t>(y) * W + x];
        return v >= 0 && v < obstacle_threshold;
    };

    // The robot's own footprint cell can momentarily read as occupied/
    // unknown (SLAM noise, or the map not yet refreshed around it). Snap to
    // the nearest passable cell within a small radius so a robot is never
    // stranded with an all-infinite distance field just because of that.
    if (!passable(src_x, src_y)) {
        int best_x = -1, best_y = -1;
        float best_d = std::numeric_limits<float>::infinity();
        constexpr int kSnapRadius = 5;
        for (int dy = -kSnapRadius; dy <= kSnapRadius; ++dy) {
            for (int dx = -kSnapRadius; dx <= kSnapRadius; ++dx) {
                const int x = src_x + dx, y = src_y + dy;
                if (!passable(x, y)) continue;
                const float d = std::hypot(static_cast<float>(dx), static_cast<float>(dy));
                if (d < best_d) { best_d = d; best_x = x; best_y = y; }
            }
        }
        if (best_x < 0) return dist;  // nothing passable nearby: give up
        src_x = best_x;
        src_y = best_y;
    }

    std::priority_queue<QNode, std::vector<QNode>, QNodeGreater> pq;
    const int src_idx = src_y * W + src_x;
    dist[static_cast<size_t>(src_idx)] = 0.0f;
    pq.push({0.0f, src_idx});

    static const int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    const float diag_step = res * 1.41421356f;

    while (!pq.empty()) {
        const QNode cur = pq.top();
        pq.pop();
        if (cur.dist > dist[static_cast<size_t>(cur.idx)]) continue;  // stale entry

        const int x = cur.idx % W;
        const int y = cur.idx / W;

        for (int k = 0; k < 8; ++k) {
            const int nx = x + kDx[k];
            const int ny = y + kDy[k];
            if (!passable(nx, ny)) continue;

            const float step = (kDx[k] != 0 && kDy[k] != 0) ? diag_step : res;
            const float nd = cur.dist + step;
            const int nidx = ny * W + nx;
            if (nd < dist[static_cast<size_t>(nidx)]) {
                dist[static_cast<size_t>(nidx)] = nd;
                pq.push({nd, nidx});
            }
        }
    }
    return dist;
}

}  // namespace

int8_t owner_at(const PartitionFields& fields, double wx, double wy) {
    if (fields.width <= 0 || fields.height <= 0 || fields.resolution <= 0.0) return -1;

    const int gx = static_cast<int>(std::floor((wx - fields.origin_x) / fields.resolution));
    const int gy = static_cast<int>(std::floor((wy - fields.origin_y) / fields.resolution));
    if (gx < 0 || gx >= fields.width || gy < 0 || gy >= fields.height) return -1;

    const size_t idx = static_cast<size_t>(gy) * fields.width + static_cast<size_t>(gx);
    if (idx >= fields.owner.size()) return -1;
    return fields.owner[idx];
}

PartitionFields compute_partition(
    const nav_msgs::msg::OccupancyGrid& map,
    const std::vector<RobotPose>& robots,
    int8_t obstacle_threshold,
    const PartitionFields* previous,
    double hysteresis_margin_m)
{
    PartitionFields out;
    out.width      = static_cast<int>(map.info.width);
    out.height     = static_cast<int>(map.info.height);
    out.resolution = map.info.resolution;
    out.origin_x   = map.info.origin.position.x;
    out.origin_y   = map.info.origin.position.y;

    const size_t N = static_cast<size_t>(out.width) * static_cast<size_t>(out.height);
    out.owner.assign(N, -1);
    out.second_owner.assign(N, -1);
    out.dist_owner.assign(N, std::numeric_limits<float>::infinity());
    out.dist_second.assign(N, std::numeric_limits<float>::infinity());
    out.unreached_is_unknown.assign(N, 0);

    if (out.width <= 0 || out.height <= 0 || robots.empty() || out.resolution <= 0.0)
        return out;

    const bool apply_hysteresis = (previous != nullptr) && (hysteresis_margin_m > 0.0);
    std::vector<std::vector<float>> distance_fields;
    distance_fields.reserve(robots.size());
    for (size_t r = 0; r < robots.size(); ++r) {
        const int gx = static_cast<int>(
            std::floor((robots[r].x - out.origin_x) / out.resolution));
        const int gy = static_cast<int>(
            std::floor((robots[r].y - out.origin_y) / out.resolution));

        distance_fields.push_back(dijkstra_from(map, gx, gy, obstacle_threshold));
    }

    // Compute raw nearest/second-nearest distances first. Apply hysteresis only
    // to the ownership decision, never to the stored distances: this keeps the
    // shared band geometrically correct and prevents the stability margin from
    // contaminating later recomputations.
    for (size_t i = 0; i < N; ++i) {
        float best = std::numeric_limits<float>::infinity();
        float second = std::numeric_limits<float>::infinity();
        int8_t best_robot = -1;
        int8_t second_robot = -1;
        for (size_t r = 0; r < robots.size(); ++r) {
            const float d = distance_fields[r][i];
            if (d < best) {
                second = best;
                second_robot = best_robot;
                best = d;
                best_robot = static_cast<int8_t>(r);
            } else if (d < second) {
                second = d;
                second_robot = static_cast<int8_t>(r);
            }
        }

        int8_t chosen = best_robot;
        if (apply_hysteresis) {
            const int x = static_cast<int>(i % static_cast<size_t>(out.width));
            const int y = static_cast<int>(i / static_cast<size_t>(out.width));
            const double wx = out.origin_x + (x + 0.5) * out.resolution;
            const double wy = out.origin_y + (y + 0.5) * out.resolution;
            const int8_t old_owner = owner_at(*previous, wx, wy);
            if (old_owner >= 0 && static_cast<size_t>(old_owner) < robots.size() &&
                old_owner != best_robot) {
                const float old_distance = distance_fields[static_cast<size_t>(old_owner)][i];
                // Ownership changes only when the new robot is closer by more
                // than the configured margin. Robot positions still affect the
                // raw distances, but small motion/map changes do not flip cells.
                if (std::isfinite(old_distance) &&
                    best + static_cast<float>(hysteresis_margin_m) >= old_distance) {
                    chosen = old_owner;
                }
            }
        }

        if (chosen < 0 || !std::isfinite(distance_fields[static_cast<size_t>(chosen)][i])) {
            // 誰にも届かなかったセル。地図上でまだ未観測(-1)なら、統合地図が
            // このロボット自身の探査最前線にまだ追いついていないだけの一時的な
            // ラグ。地図上は既知の自由空間なのに届かないなら、本当に(壁などで)
            // 分断された領域。build_mask() 側でこの区別に応じて扱いを変える。
            out.unreached_is_unknown[i] = (map.data[i] == -1) ? 1 : 0;
            continue;
        }

        out.owner[i] = chosen;
        out.dist_owner[i] = distance_fields[static_cast<size_t>(chosen)][i];
        if (chosen == best_robot) {
            out.second_owner[i] = second_robot;
            out.dist_second[i] = second;
        } else {
            out.second_owner[i] = best_robot;
            out.dist_second[i] = best;
        }
    }

    return out;
}

nav_msgs::msg::OccupancyGrid build_mask(
    const PartitionFields& fields,
    int robot_index,
    double buffer_width_m)
{
    nav_msgs::msg::OccupancyGrid grid;
    grid.info.width      = static_cast<uint32_t>(std::max(0, fields.width));
    grid.info.height     = static_cast<uint32_t>(std::max(0, fields.height));
    grid.info.resolution = static_cast<float>(fields.resolution);
    grid.info.origin.position.x    = fields.origin_x;
    grid.info.origin.position.y    = fields.origin_y;
    grid.info.origin.orientation.w = 1.0;

    const size_t N = fields.owner.size();
    grid.data.assign(N, -1);

    for (size_t i = 0; i < N; ++i) {
        const int8_t own = fields.owner[i];
        if (own < 0) {
            // 未観測のラグなら-1(in_own_territory側で無制約=許可扱い)。
            // 既知の自由空間なのに分断されている場合は、誰の領域でもない
            // 確定領域(0)と同じ扱いにして、壁の向こう側のような孤立した
            // 未割当エリアのフロンティアが選ばれないようにする。
            grid.data[i] = (i < fields.unreached_is_unknown.size() &&
                            fields.unreached_is_unknown[i]) ? -1 : 0;
            continue;
        }

        if (own == robot_index) {
            const bool shared =
                (fields.second_owner[i] >= 0) &&
                ((fields.dist_second[i] - fields.dist_owner[i]) < static_cast<float>(buffer_width_m));
            grid.data[i] = shared ? 50 : 100;
        } else {
            // Someone else's exclusive territory, unless this robot is the
            // second-nearest and within the buffer band — the band is
            // symmetric around the boundary so both sides see it as shared.
            const bool i_am_second_within_buffer =
                (fields.second_owner[i] == static_cast<int8_t>(robot_index)) &&
                ((fields.dist_second[i] - fields.dist_owner[i]) < static_cast<float>(buffer_width_m));
            grid.data[i] = i_am_second_within_buffer ? 50 : 0;
        }
    }
    return grid;
}

bool in_own_territory(const nav_msgs::msg::OccupancyGrid& mask, double wx, double wy,
                      double search_radius_m) {
    const auto& info = mask.info;
    if (info.width == 0 || info.height == 0 || info.resolution <= 0.0f) return true;

    const int W = static_cast<int>(info.width);
    const int H = static_cast<int>(info.height);
    const int gx = static_cast<int>(std::floor((wx - info.origin.position.x) / info.resolution));
    const int gy = static_cast<int>(std::floor((wy - info.origin.position.y) / info.resolution));

    // 範囲内なら値を、範囲外なら-1(未観測と同じ扱い)を返す。
    auto value_at = [&](int x, int y) -> int8_t {
        if (x < 0 || x >= W || y < 0 || y >= H) return -1;
        const size_t idx = static_cast<size_t>(y) * W + static_cast<size_t>(x);
        return (idx < mask.data.size()) ? mask.data[idx] : static_cast<int8_t>(-1);
    };

    // 0 = 相手ロボットの確定領域、または地図上は既知なのに分断されている
    // 未割当領域(build_mask()参照)。50/100 = 自分の領域。それ以外(-1=未観測/
    // 範囲外)は、このセル単体では判定材料がない。
    {
        const int8_t v = value_at(gx, gy);
        if (v == 0) return false;
        if (v == 50 || v == 100) return true;
    }
    if (search_radius_m <= 0.0) return true;  // 探索なし: 情報なしは無制約のまま

    // センサーベース探査のフロンティア/ギャップ目標は生スキャンから直接計算
    // されるため、統合地図(=Voronoiマスク)がまだ届いていない場所に出ることが
    // 多い。その場合は格子上でリング状に外側へ探索し、最初に見つかった確定
    // セルの所有権を「一番近い担当ロボット」として採用する。
    const int max_r = std::max(1, static_cast<int>(search_radius_m / info.resolution));
    for (int r = 1; r <= max_r; ++r) {
        for (int dx = -r; dx <= r; ++dx) {
            for (int dy : {-r, r}) {
                const int8_t v = value_at(gx + dx, gy + dy);
                if (v == 0) return false;
                if (v == 50 || v == 100) return true;
            }
        }
        for (int dy = -r + 1; dy <= r - 1; ++dy) {
            for (int dx : {-r, r}) {
                const int8_t v = value_at(gx + dx, gy + dy);
                if (v == 0) return false;
                if (v == 50 || v == 100) return true;
            }
        }
    }
    return true;  // 探索半径内に情報なし: 無制約のまま
}

}  // namespace voronoi
