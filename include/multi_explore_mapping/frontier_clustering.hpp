#pragma once
// フロンティアセルのクラスタリング(ROS 非依存のヘッダのみ)。
//
// 元の実装は「8 近傍(隣り合うセル)」でつなげていた。ここでは「チェビシェフ距離が
// link_cells 以内のフロンティアセル」までを同じクラスタにつなぐ。
//   link_cells = 1 : 元の 8 近傍と同じ(結果もセルの出る順序も同じ)
//   link_cells = 4 : x, y 方向とも 4 セル以内(9x9 の窓)。間に最大 3 セル空いていてもつなぐ。
//
// 目的: LiDAR は遠方で光線の間隔が広がり、光線と光線の間の未知セルのせいで
//       フロンティアセルが途切れる。途切れた帯が別々の小さいクラスタになるのを防ぐ。
// 地図(OccupancyGrid)は書き換えない。MATLAB の clusterFrontiers(extractFrontiers.m)と同じ手順。

#include <vector>
#include <queue>

namespace multi_explore_mapping {

// 近傍オフセットの作成。ノード起動時に 1 回だけ作って使い回す。
// 順序は MATLAB 版と同じ(結果の再現性のため。代表点の同点判定に効く):
//   link_cells <= 1 : {1,-1,0,0,1,1,-1,-1} / {0,0,1,-1,1,-1,1,-1}(元の実装と同じ)
//   link_cells >= 2 : dx を -L..L の外側ループ、dy を -L..L の内側ループ、(0,0) は除く
inline void buildLinkOffsets(int link_cells, std::vector<int> &dx, std::vector<int> &dy)
{
    dx.clear();
    dy.clear();
    if (link_cells <= 1) {
        dx = {1, -1, 0, 0, 1, 1, -1, -1};
        dy = {0, 0, 1, -1, 1, -1, 1, -1};
        return;
    }
    for (int ox = -link_cells; ox <= link_cells; ++ox) {
        for (int oy = -link_cells; oy <= link_cells; ++oy) {
            if (ox == 0 && oy == 0) continue;
            dx.push_back(ox);
            dy.push_back(oy);
        }
    }
}

// CellT は int x, y を持つ型({x, y} で作れること)。
// frontier_cells の順に未訪問セルを起点にして、幅優先でつながるセルを集める。
// 戻り値: クラスタごとのセル列(幅優先の訪問順。起点のセルが先頭)
template <typename CellT>
std::vector<std::vector<CellT>> clusterFrontierCells(
    const std::vector<CellT> &frontier_cells, int width, int height,
    const std::vector<int> &dx, const std::vector<int> &dy)
{
    std::vector<std::vector<CellT>> clusters;
    if (frontier_cells.empty() || width <= 0 || height <= 0) return clusters;

    std::vector<bool> is_frontier(static_cast<size_t>(width) * height, false);
    for (const auto &c : frontier_cells) {
        is_frontier[static_cast<size_t>(c.y) * width + c.x] = true;
    }

    std::vector<bool> visited(static_cast<size_t>(width) * height, false);
    const size_t n_off = dx.size();

    for (const auto &start : frontier_cells) {
        const size_t idx = static_cast<size_t>(start.y) * width + start.x;
        if (visited[idx]) continue;

        std::vector<CellT> cluster;
        std::queue<CellT> bfs;
        bfs.push(start);
        visited[idx] = true;

        while (!bfs.empty()) {
            CellT cur = bfs.front();
            bfs.pop();
            cluster.push_back(cur);

            for (size_t d = 0; d < n_off; ++d) {
                const int nx = cur.x + dx[d];
                const int ny = cur.y + dy[d];
                if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
                const size_t nidx = static_cast<size_t>(ny) * width + nx;
                if (!visited[nidx] && is_frontier[nidx]) {
                    visited[nidx] = true;
                    bfs.push(CellT{nx, ny});
                }
            }
        }
        clusters.push_back(std::move(cluster));
    }
    return clusters;
}

}  // namespace multi_explore_mapping
