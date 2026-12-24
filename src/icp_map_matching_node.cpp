#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <opencv2/opencv.hpp>
#include <Eigen/Dense>
#include "multi_explore_mapping/icp.hpp"
#include <algorithm>
#include <functional>
#include <limits>
#include <random>
#include <unordered_map>

using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
using PointCloud2   = sensor_msgs::msg::PointCloud2;

// Hub-and-spoke map merging for N robots: robot_names[0] is the fixed
// reference frame. Every other robot is independently ICP-aligned directly
// onto that same reference (not onto each other, and not through a chain),
// so alignment error never compounds across robots the way a sequential
// chain (2->3->4->...) would. This mirrors the common practical recipe in
// the multi-robot map-merging literature (pick one map frame as the common
// reference, register every other map to it) without requiring a full
// pose-graph optimizer, which would be overkill for this indoor 2D case.
class ICPMapMatchingNode : public rclcpp::Node {
public:
    ICPMapMatchingNode() : rclcpp::Node("icp_map_matching") {
        declare_parameter("robot_names", std::vector<std::string>{"robot_1", "robot_2"});
        // init_x/init_y/init_yaw は robot_names と同じ並び順・同じ長さの配列。
        // robot_names[0] が基準ロボット(常に補正なしで配置される)。
        declare_parameter("init_x",   std::vector<double>{0.0, 0.0});
        declare_parameter("init_y",   std::vector<double>{0.0, 0.0});
        declare_parameter("init_yaw", std::vector<double>{0.0, 0.0});
        declare_parameter("max_icp_iterations",           50);
        declare_parameter("icp_convergence_threshold",    0.05);
        declare_parameter("max_correspondence_distance",  0.5);   // メートル
        declare_parameter("overlap_filter_margin",        2.0);   // メートル
        // 補正による点の移動量の上限 [m]。超えた ICP 結果は棄却して初期位置のまま使う。
        // 廊下のような地形では ICP が壁沿いに滑り、対応点の誤差が小さいまま大きくずれる。
        // TF (map -> <robot>/map) は固定の恒等変換で ICP 補正は反映されないため、
        // 大きな補正は「地図の壁」と「ロボットの位置」のずれになり経路計画が失敗する。
        declare_parameter("max_icp_correction",           0.2);
        // /map の周囲に付ける未知領域の余白 [m]。センサーベース探査の目標は LiDAR の
        // 最大距離(3.5m) + gap_target_push(0.5m) 先まで置かれ、まだ地図にない場所を指す。
        // 余白が小さいと目標が大域コストマップの範囲外になり、Nav2 の経路計画が必ず失敗する。
        declare_parameter("map_margin_m",                 4.0);
        declare_parameter("max_feature_points",           1500);
        // 特徴点を空間均一化するボクセルグリッドのセルサイズ [m]。
        // ランダム削減の代わりに使い、壁密集部への偏りを防ぐ。
        // 大きいほど点数が減り高速だが精度も落ちる。0.1〜0.25 が目安。
        declare_parameter("voxel_size",                  0.15);
        // マップが大きくなるほど Canny/書き込みコストが増えるため、
        // マージ書き込みのみこの倍率でグリッドを縮小する (1=無効)。
        declare_parameter("map_downsample_factor",        2);
        // 統合処理の目標周期。処理が長引いても詰まらないよう、毎回 処理後に再スケジュールする。
        declare_parameter("target_period_sec",            2.0);

        robot_names_ = get_parameter("robot_names").as_string_array();
        if (robot_names_.empty()) {
            RCLCPP_ERROR(get_logger(), "robot_names is empty — nothing to merge");
            robot_names_ = {"robot_1"};
        }
        init_poses_ = load_init_poses(robot_names_.size());

        map_pub_ = create_publisher<OccupancyGrid>(
            "/map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());

        // ロボットごとに: マップ購読 + ボクセル均一化済み特徴点群(RViz確認用)配信
        for (const auto& name : robot_names_) {
            feature_pubs_.push_back(create_publisher<PointCloud2>(
                "/icp_matching/" + name + "_features",
                rclcpp::QoS(rclcpp::KeepLast(1)).transient_local()));

            map_subs_.push_back(create_subscription<OccupancyGrid>(
                "/" + name + "/map",
                rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
                [this, name](OccupancyGrid::SharedPtr msg) {
                    std::lock_guard<std::mutex> lk(maps_mutex_);
                    maps_[name] = std::move(msg);
                }));
        }

        schedule_next_cycle(0.5);  // 起動直後は最初のマップ到着を少し待つ

        RCLCPP_INFO(get_logger(), "ICP Map Matching Node started (%zu robots, reference=%s)",
            robot_names_.size(), robot_names_.front().c_str());
    }

private:
    struct Pose2D { float x, y, yaw; };

    // init_x/init_y/init_yaw を robot_names と同じ長さに揃えて読む。
    // 長さが足りない分は 0.0 で埋める(設定漏れでクラッシュさせないため)。
    std::vector<Pose2D> load_init_poses(size_t n) {
        auto ix = get_parameter("init_x").as_double_array();
        auto iy = get_parameter("init_y").as_double_array();
        auto iw = get_parameter("init_yaw").as_double_array();
        if (ix.size() != n || iy.size() != n || iw.size() != n) {
            RCLCPP_WARN(get_logger(),
                "init_x/init_y/init_yaw length (%zu/%zu/%zu) != robot_names length (%zu); "
                "missing entries default to 0.0",
                ix.size(), iy.size(), iw.size(), n);
        }
        std::vector<Pose2D> poses(n, Pose2D{0.0f, 0.0f, 0.0f});
        for (size_t i = 0; i < n; ++i) {
            poses[i] = Pose2D{
                i < ix.size() ? (float)ix[i] : 0.0f,
                i < iy.size() ? (float)iy[i] : 0.0f,
                i < iw.size() ? (float)iw[i] : 0.0f};
        }
        return poses;
    }

    // 処理後に経過時間を見て次回待機時間を決める one-shot タイマー。
    // 固定周期の wall timer だと処理が周期を超えた際に呼び出しが
    // 詰まったりバーストしたりするため、自己再スケジュール方式にする。
    void schedule_next_cycle(double delay_sec) {
        timer_ = create_wall_timer(
            std::chrono::duration<double>(std::max(0.05, delay_sec)),
            [this]() { run_cycle(); });
    }

    void run_cycle() {
        timer_->cancel();
        const auto t0 = std::chrono::steady_clock::now();
        icp_matching();
        const double elapsed =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        const double period = get_parameter("target_period_sec").as_double();

        RCLCPP_INFO(get_logger(), "ICP cycle: %.3fs (target %.2fs)%s",
            elapsed, period, (elapsed > period) ? " — falling behind, running back-to-back" : "");

        schedule_next_cycle(period - elapsed);
    }

    // 2D ボクセルグリッドフィルタ: 空間を cell_size [m] のセルに分割し、
    // 各セル内の点群重心を1点だけ残す。
    // ランダム削減と比較して:
    //   - 壁密集部の点が間引かれ、広域カバレッジが均等になる
    //   - ICP の対応が偏らないためマッチング精度が上がる
    //   - 点数が空間範囲に比例して自動的に抑制される
    Eigen::MatrixXf voxel_grid_filter(
        const std::vector<Eigen::Vector2f>& pts, float cell_size)
    {
        if (pts.empty()) return Eigen::MatrixXf(0, 2);

        // key = (ix + offset) * stride + (iy + offset)
        // offset=100000 で座標が −5000m〜+5000m の範囲を扱える
        constexpr int64_t OFFSET = 100000LL;
        constexpr int64_t STRIDE = 200001LL;
        std::unordered_map<int64_t, std::pair<Eigen::Vector2f, int>> cells;
        cells.reserve(pts.size());

        for (const auto& p : pts) {
            const int64_t ix = static_cast<int64_t>(std::floor(p.x() / cell_size));
            const int64_t iy = static_cast<int64_t>(std::floor(p.y() / cell_size));
            const int64_t key = (ix + OFFSET) * STRIDE + (iy + OFFSET);
            // cells[key] だと Eigen::Vector2f が未初期化のまま加算され NaN/ゴミ値になる
            auto& [acc, cnt] = cells.try_emplace(key, Eigen::Vector2f::Zero(), 0).first->second;
            acc += p;
            ++cnt;
        }

        Eigen::MatrixXf result(static_cast<int>(cells.size()), 2);
        int i = 0;
        for (const auto& [k, vc] : cells)
            result.row(i++) = (vc.first / static_cast<float>(vc.second)).transpose();
        return result;
    }

    // Nx2 の特徴点行列を RViz 表示用の PointCloud2 (z=0, frame_id="map") に変換
    PointCloud2 to_point_cloud2(const Eigen::MatrixXf& pts, const rclcpp::Time& stamp) {
        PointCloud2 cloud;
        cloud.header.frame_id = "map";
        cloud.header.stamp    = stamp;
        cloud.height    = 1;
        cloud.is_bigendian = false;
        cloud.is_dense     = true;

        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(pts.rows());

        sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
        for (int i = 0; i < pts.rows(); ++i, ++iter_x, ++iter_y, ++iter_z) {
            *iter_x = pts(i, 0);
            *iter_y = pts(i, 1);
            *iter_z = 0.0f;
        }
        return cloud;
    }

    // OccupancyGrid を factor 倍粗いグリッドに縮小する。
    // 占有(100) > 空き(0) > 未知(-1) の優先度でブロックを縮約し、
    // 縮小によって障害物セルが消えてしまわないようにする。
    OccupancyGrid::SharedPtr downsample(const OccupancyGrid::SharedPtr& src, int factor) {
        if (factor <= 1) return src;

        auto dst = std::make_shared<OccupancyGrid>();
        dst->header = src->header;
        dst->info   = src->info;
        dst->info.resolution = src->info.resolution * factor;

        const int W  = (int)src->info.width;
        const int H  = (int)src->info.height;
        const int dW = (W + factor - 1) / factor;
        const int dH = (H + factor - 1) / factor;
        dst->info.width  = (uint32_t)dW;
        dst->info.height = (uint32_t)dH;
        dst->data.assign((size_t)dW * dH, -1);

        for (int row = 0; row < H; ++row) {
            const int drow = row / factor;
            for (int col = 0; col < W; ++col) {
                const int8_t v = src->data[row * W + col];
                const int didx = drow * dW + (col / factor);
                if (dst->data[didx] < v) dst->data[didx] = v;
            }
        }
        return dst;
    }

    // OccupancyGrid のエッジ点を世界座標(メートル)で抽出
    // world = R(yaw) * local + (init_x, init_y)
    // local = (origin_x + col*res, origin_y + row*res)
    Eigen::MatrixXf extract_world_points(
        const OccupancyGrid::SharedPtr& grid,
        const Pose2D& pose)
    {
        const int W   = (int)grid->info.width;
        const int H   = (int)grid->info.height;
        const float res = grid->info.resolution;
        const float ox  = grid->info.origin.position.x;
        const float oy  = grid->info.origin.position.y;
        const float c   = std::cos(pose.yaw);
        const float s   = std::sin(pose.yaw);

        // OccupancyGrid → CV_8U
        cv::Mat img(H, W, CV_8U);
        for (int row = 0; row < H; ++row)
            for (int col = 0; col < W; ++col) {
                int8_t v = grid->data[row * W + col];
                img.at<uint8_t>(row, col) =
                    (v < 0) ? 128u : (v > 50) ? 255u : 0u;
            }

        cv::Mat edges;
        cv::Canny(img, edges, 50, 150);

        std::vector<Eigen::Vector2f> pts;
        pts.reserve(4096);
        for (int row = 0; row < H; ++row)
            for (int col = 0; col < W; ++col)
                if (edges.at<uint8_t>(row, col) > 0) {
                    // pixel → ローカルmap座標 → 世界座標
                    float lx = ox + col * res;
                    float ly = oy + row * res;
                    pts.push_back({c*lx - s*ly + pose.x,
                                   s*lx + c*ly + pose.y});
                }

        // ボクセルグリッドフィルタで空間均一化:
        // Canny エッジは壁付近に密集しがちなため、ランダム削減だと偏った点群になる。
        // セル重心1点ずつを残すことで ICP の対応が均等に取れ、精度が向上する。
        const float voxel = (float)get_parameter("voxel_size").as_double();
        Eigen::MatrixXf filtered = voxel_grid_filter(pts, voxel);

        // 安全上限: ボクセル後でも多すぎる場合はランダム削減で最終調整
        const int max_pts = (int)get_parameter("max_feature_points").as_int();
        if (filtered.rows() > max_pts) {
            std::vector<int> idx(filtered.rows());
            std::iota(idx.begin(), idx.end(), 0);
            std::default_random_engine rng(42);
            std::shuffle(idx.begin(), idx.end(), rng);
            idx.resize(max_pts);
            Eigen::MatrixXf trimmed(max_pts, 2);
            for (int i = 0; i < max_pts; ++i) trimmed.row(i) = filtered.row(idx[i]);
            return trimmed;
        }
        return filtered;
    }

    // reference の包含バウンディングボックス(+ margin)に入る pts だけを返す
    // これにより両マップの重複領域のみで ICP を実行できる
    Eigen::MatrixXf filter_to_bbox(
        const Eigen::MatrixXf& pts,
        const Eigen::MatrixXf& reference,
        float margin)
    {
        if (pts.rows() == 0 || reference.rows() == 0) return pts;

        const float min_x = reference.col(0).minCoeff() - margin;
        const float max_x = reference.col(0).maxCoeff() + margin;
        const float min_y = reference.col(1).minCoeff() - margin;
        const float max_y = reference.col(1).maxCoeff() + margin;

        std::vector<Eigen::Vector2f> valid;
        valid.reserve(pts.rows());
        for (int i = 0; i < pts.rows(); ++i) {
            float x = pts(i, 0), y = pts(i, 1);
            if (x >= min_x && x <= max_x && y >= min_y && y <= max_y)
                valid.push_back(pts.row(i));
        }

        Eigen::MatrixXf result((int)valid.size(), 2);
        for (int i = 0; i < (int)valid.size(); ++i)
            result.row(i) = valid[i].transpose();
        return result;
    }

    // N台分のマップを世界座標でマージして /map をパブリッシュ。
    // maps[0](基準ロボット)は常に補正なし、maps[1..]はそれぞれの
    // (R_icp[k], t_icp[k]) で初期配置からの補正を適用する。
    void merge_and_publish(
        const std::vector<OccupancyGrid::SharedPtr>& maps,
        const std::vector<Pose2D>& inits,
        const std::vector<Eigen::Matrix2f>& R_icp,
        const std::vector<Eigen::Vector2f>& t_icp)
    {
        const size_t n = maps.size();
        const float res = maps[0]->info.resolution;

        // ローカルmap座標 → 初期世界座標 → ICP補正後世界座標 (ロボットk)
        auto to_world = [&](size_t k, float lx, float ly) -> std::pair<float,float> {
            const float c = std::cos(inits[k].yaw), s = std::sin(inits[k].yaw);
            float wx = c*lx - s*ly + inits[k].x;
            float wy = s*lx + c*ly + inits[k].y;
            Eigen::Vector2f p = R_icp[k] * Eigen::Vector2f(wx, wy) + t_icp[k];
            return {p(0), p(1)};
        };

        // 全ロボット・全マップ4隅の世界座標バウンディングボックス
        float min_x = 1e9f, min_y = 1e9f, max_x = -1e9f, max_y = -1e9f;
        for (size_t k = 0; k < n; ++k) {
            const float ox = maps[k]->info.origin.position.x;
            const float oy = maps[k]->info.origin.position.y;
            const float w  = maps[k]->info.width  * maps[k]->info.resolution;
            const float h  = maps[k]->info.height * maps[k]->info.resolution;
            const std::pair<float,float> corners[4] = {
                to_world(k, ox,   oy  ), to_world(k, ox+w, oy  ),
                to_world(k, ox,   oy+h), to_world(k, ox+w, oy+h),
            };
            for (const auto& c : corners) {
                min_x = std::min(min_x, c.first);  max_x = std::max(max_x, c.first);
                min_y = std::min(min_y, c.second); max_y = std::max(max_y, c.second);
            }
        }

        const float margin  = std::max(
            res * 2.0f, (float)get_parameter("map_margin_m").as_double());
        const float mox     = min_x - margin;
        const float moy     = min_y - margin;
        const int   merged_W = (int)std::ceil((max_x - min_x + 2.0f*margin) / res) + 1;
        const int   merged_H = (int)std::ceil((max_y - min_y + 2.0f*margin) / res) + 1;

        OccupancyGrid merged;
        merged.header.stamp              = now();
        merged.header.frame_id           = "map";
        merged.info.resolution           = res;
        merged.info.width                = (uint32_t)merged_W;
        merged.info.height               = (uint32_t)merged_H;
        merged.info.origin.position.x    = mox;
        merged.info.origin.position.y    = moy;
        merged.info.origin.orientation.w = 1.0;
        merged.data.assign(merged_W * merged_H, -1);

        // ソースマップのピクセルを世界座標変換してマージグリッドへ書き込む
        // 占有(100) > 空き(0) > 未知(-1) の優先度でマージ
        auto write_map = [&](const OccupancyGrid::SharedPtr& map, size_t k) {
            const int   mW   = (int)map->info.width;
            const int   mH   = (int)map->info.height;
            const float mres = map->info.resolution;
            const float mox_ = map->info.origin.position.x;
            const float moy_ = map->info.origin.position.y;

            for (int row = 0; row < mH; ++row) {
                for (int col = 0; col < mW; ++col) {
                    const int8_t val = map->data[row * mW + col];
                    if (val < 0) continue;

                    float lx = mox_ + col * mres;
                    float ly = moy_ + row * mres;
                    auto [wx, wy] = to_world(k, lx, ly);

                    const int mx = (int)std::round((wx - mox) / res);
                    const int my = (int)std::round((wy - moy) / res);
                    if (mx < 0 || mx >= merged_W || my < 0 || my >= merged_H) continue;

                    const int idx = my * merged_W + mx;
                    if (merged.data[idx] < val)
                        merged.data[idx] = val;
                }
            }
        };

        for (size_t k = 0; k < n; ++k) write_map(maps[k], k);

        map_pub_->publish(merged);
        RCLCPP_INFO(get_logger(),
            "Published merged /map: %dx%d cells, origin=(%.2f, %.2f), robots=%zu",
            merged_W, merged_H, mox, moy, n);
    }

    void icp_matching() {
        const size_t n = robot_names_.size();
        std::vector<OccupancyGrid::SharedPtr> maps(n);
        {
            std::lock_guard<std::mutex> lk(maps_mutex_);
            for (size_t i = 0; i < n; ++i) {
                auto it = maps_.find(robot_names_[i]);
                if (it == maps_.end()) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                        "Waiting for map from %s...", robot_names_[i].c_str());
                    return;
                }
                maps[i] = it->second;
            }
        }

        const int   max_iter       = (int)get_parameter("max_icp_iterations").as_int();
        const float conv_thresh    = (float)get_parameter("icp_convergence_threshold").as_double();
        const float max_corr_dist  = (float)get_parameter("max_correspondence_distance").as_double();
        const float overlap_margin = (float)get_parameter("overlap_filter_margin").as_double();
        const float max_correction = (float)get_parameter("max_icp_correction").as_double();
        const int   merge_factor   = (int)get_parameter("map_downsample_factor").as_int();

        // 特徴点抽出は元解像度マップで実施（ダウンサンプルなし）→ 高精度 Canny エッジ。
        // 点数制御はボクセルグリッドフィルタが担うため、マップ縮小は不要。
        std::vector<Eigen::MatrixXf> pts(n);
        const auto feature_stamp = now();
        for (size_t i = 0; i < n; ++i) {
            pts[i] = extract_world_points(maps[i], init_poses_[i]);
            feature_pubs_[i]->publish(to_point_cloud2(pts[i], feature_stamp));
        }
        RCLCPP_INFO(get_logger(), "World-frame feature points (voxel-filtered): %s=%ld (reference)",
            robot_names_[0].c_str(), pts[0].rows());

        // マージ用ダウンサンプル済みマップ (フォールバック含む全 merge_and_publish で共用)
        std::vector<OccupancyGrid::SharedPtr> maps_ds(n);
        for (size_t i = 0; i < n; ++i) maps_ds[i] = downsample(maps[i], merge_factor);

        // robot_names_[0] が基準。R_icp[0]/t_icp[0] は常に恒等変換(ハブ自身は補正しない)。
        std::vector<Eigen::Matrix2f> Rs(n, Eigen::Matrix2f::Identity());
        std::vector<Eigen::Vector2f> ts(n, Eigen::Vector2f::Zero());

        if (pts[0].rows() < 10) {
            RCLCPP_WARN(get_logger(),
                "Reference robot %s has too few features (%ld) — merging with initial poses only",
                robot_names_[0].c_str(), pts[0].rows());
            merge_and_publish(maps_ds, init_poses_, Rs, ts);
            return;
        }

        // 基準(robot_names_[0])以外を、それぞれ独立に基準へ ICP 位置合わせする
        // (ロボット同士ではなく毎回同じ基準に合わせるので、チェーン方式のような
        // 誤差の積み重ねが起きない)。
        for (size_t k = 1; k < n; ++k) {
            if (pts[k].rows() < 10) {
                RCLCPP_WARN(get_logger(),
                    "%s has too few features (%ld) — using initial pose only",
                    robot_names_[k].c_str(), pts[k].rows());
                continue;  // Rs[k]/ts[k] は恒等変換のまま
            }

            // 重複領域のみに絞り込む: 基準とこのロボットの特徴点の双方の
            // バウンディングボックス内にある点だけを使う。
            Eigen::MatrixXf pts_k_overlap   = filter_to_bbox(pts[k],    pts[0], overlap_margin);
            Eigen::MatrixXf pts_ref_overlap = filter_to_bbox(pts[0], pts[k],    overlap_margin);

            RCLCPP_INFO(get_logger(), "Overlap region: %s(ref)=%ld, %s=%ld pts",
                robot_names_[0].c_str(), pts_ref_overlap.rows(),
                robot_names_[k].c_str(), pts_k_overlap.rows());

            if (pts_ref_overlap.rows() < 10 || pts_k_overlap.rows() < 10) {
                RCLCPP_WARN(get_logger(),
                    "%s does not overlap the reference map sufficiently — using initial pose only",
                    robot_names_[k].c_str());
                continue;
            }

            // ICP: pts_k_overlap を pts_ref_overlap に位置合わせ
            icp::ICP icp_algo(max_iter, conv_thresh, max_corr_dist);
            icp::ICPResult result = icp_algo.align(pts_k_overlap, pts_ref_overlap);

            const float angle_deg =
                std::atan2(result.R(1,0), result.R(0,0)) * 180.0f / M_PI;
            RCLCPP_INFO(get_logger(),
                "ICP %s->%s: iter=%d, error=%.4f m, valid_corr=%d, dx=%.4f m, dy=%.4f m, rot=%.2f deg",
                robot_names_[k].c_str(), robot_names_[0].c_str(),
                result.iterations, result.final_error, result.valid_correspondences,
                result.t(0), result.t(1), angle_deg);

            if (result.final_error > 0.5f || result.valid_correspondences < 10) {
                RCLCPP_WARN(get_logger(),
                    "ICP result unreliable for %s (error=%.4f m, valid=%d) — using initial pose only",
                    robot_names_[k].c_str(), result.final_error, result.valid_correspondences);
                continue;
            }

            // 対応点の誤差では壁沿いの滑りを検出できないので、補正による移動量で判定する。
            const Eigen::MatrixXf moved =
                (pts[k] * result.R.transpose()).rowwise() + result.t.transpose();
            const float max_shift = (moved - pts[k]).rowwise().norm().maxCoeff();
            if (max_shift > max_correction) {
                RCLCPP_WARN(get_logger(),
                    "ICP correction too large for %s (max shift=%.3f m > %.3f m) — using initial pose only",
                    robot_names_[k].c_str(), max_shift, max_correction);
                continue;
            }

            Rs[k] = result.R;
            ts[k] = result.t;
        }

        // マージ書き込みループは H*W に比例するためダウンサンプル済みマップを使用。
        // 特徴点抽出は元解像度で行ったため ICP 精度には影響しない。
        merge_and_publish(maps_ds, init_poses_, Rs, ts);
    }

    std::vector<std::string> robot_names_;
    std::vector<Pose2D>      init_poses_;

    rclcpp::Publisher<OccupancyGrid>::SharedPtr                  map_pub_;
    std::vector<rclcpp::Publisher<PointCloud2>::SharedPtr>       feature_pubs_;
    std::vector<rclcpp::Subscription<OccupancyGrid>::SharedPtr>  map_subs_;
    rclcpp::TimerBase::SharedPtr                                 timer_;
    std::map<std::string, OccupancyGrid::SharedPtr>              maps_;
    std::mutex                                                   maps_mutex_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ICPMapMatchingNode>());
    rclcpp::shutdown();
    return 0;
}
