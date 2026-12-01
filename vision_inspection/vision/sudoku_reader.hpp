#pragma once

// 数独读取器：把 sudoku.hpp 的单块识别升级为"连续多帧一致才确认"。
// 单帧误识别、低置信度拒识和数字跳变都不会直接把错误格值发出去。
#include "sudoku.hpp"
#include <algorithm>
#include <array>
#include <iostream>
#include <optional>
#include <string>
#include <vector>
namespace sudoku {

// 一块刚通过连续一致检查的子块。
struct ConfirmedTile {
    std::uint8_t index = 0;
    Grid3 cells{};
};

class TileReader {
public:
    // 某一块最近一次识别的状态，既用于确认逻辑，也用于终端打印。
    struct State {
        Grid3 cells{};                          // 本帧格值，未识别格为 0
        std::array<bool, 9> recognized{};       // 每格是否识别成功
        double confidence = 0;                  // 本帧九格中识别成功的比例
        Grid3 last{};                           // 上一次参与比较的格值
        int streak = 0;                         // 连续一致帧数
        bool haveLast = false;
        bool reported = false;                  // 本次格值已上报，避免重复发送
        bool localized = false;                 // 本帧是否找到这对 Tag
        bool recognizedAll = false;             // 本帧九格是否全部识别
        bool confirmed = false;                 // 是否已通过连续一致确认
        // 本帧未确认时的原因，用于现场定位"看到 Tag 却不出数字"。不参与判定。
        std::string reason = "no attempt";
    };

    // 连续多少帧完全一致才认可一块。1 = 不做多帧确认（仅调试用）。
    explicit TileReader(int confirmationFrames = 2)
        : confirmationFrames_(std::max(1, confirmationFrames)), templates_(makeDigitTemplates()) {}

    // 单块确认状态机：usable 表示本帧该块定位成功且九格都已识别。
    // 连续 confirmationFrames 帧格值完全一致才返回刚确认的块；
    // 已确认的同一结果不会重复返回，格值变化后需要重新确认。
    std::optional<ConfirmedTile> observe(int index, bool usable, const Grid3& cells) {
        if (index < 0 || index > 3) return std::nullopt;
        auto& state = states_[static_cast<std::size_t>(index)];
        if (!usable) { state = State{}; return std::nullopt; }
        if (!state.haveLast || state.last != cells) {
            state.last = cells;
            state.haveLast = true;
            state.streak = 1;
            state.reported = false;
            state.confirmed = false; // 内容变了，旧确认作废
        } else if (state.streak < confirmationFrames_) {
            ++state.streak;
        }
        if (!state.reported && state.streak >= confirmationFrames_) {
            state.reported = true;
            state.confirmed = true;
            return ConfirmedTile{static_cast<std::uint8_t>(index), cells};
        }
        return std::nullopt;
    }

    // 处理一帧，返回本帧刚达成确认的块（同帧可能有多块，也可能为空）。
    // 每块独立计数；缺 Tag、矫正失败或有未知格都会清零该块计数。
    std::vector<ConfirmedTile> readAll(const cv::Mat& bgr, const Config& c = {}) {
        std::vector<ConfirmedTile> confirmed;
        if (bgr.empty() || bgr.type() != CV_8UC3) { reset(); return confirmed; }
        const auto markers = detectTags(bgr); // 一帧只做一次 ArUco 检测
        lastIds_ = markers.ids;               // 供终端打印：判断标签族是否印对
        lastSizes_.clear();
        for (const auto& quad : markers.corners) {
            // 用四边平均长度作为该标签在画面中的像素尺寸。
            float side = 0.f;
            for (std::size_t i = 0; i < quad.size(); ++i)
                side += static_cast<float>(cv::norm(quad[(i + 1) % quad.size()] - quad[i]));
            lastSizes_.push_back(side / static_cast<float>(quad.size()));
        }
        for (int index = 0; index < 4; ++index) {
            TileObservation tile;
            const int tagA = index * 2, tagB = tagA + 1;
            const bool hasA = std::find(markers.ids.begin(), markers.ids.end(), tagA) != markers.ids.end();
            const bool hasB = std::find(markers.ids.begin(), markers.ids.end(), tagB) != markers.ids.end();
            const bool located = hasA && hasB && locateTile(bgr, markers, index, tile, c);
            const bool usable = located && recognizeGridWith(tile, c);
            // 先取一份定位失败前的上下文，避免 observe 清零后丢失原因。
            std::string reason;
            if (!hasA && !hasB) reason = "tags " + std::to_string(tagA) + "/" + std::to_string(tagB) + " absent";
            else if (!hasA || !hasB) reason = "missing tag " + std::to_string(hasA ? tagB : tagA);
            else if (!located) reason = quadRejectReason(markers, tagA, tagB);
            else if (!usable) {
                // 无格线的板子上如果误报检测到网格，切格必然偏，这里直接暴露出来。
                std::ostringstream text;
                text << "grid not recognized";
                if (tile.gridFound) text << " grid=" << tile.gridRect.x << ',' << tile.gridRect.y
                                         << ' ' << tile.gridRect.width << 'x' << tile.gridRect.height;
                else text << " grid=0 (thirds)";
                reason = text.str();
            }
            const auto done = observe(index, usable, tile.cells);
            // 记录本帧可见状态，供终端打印；必须在 observe 之后写，避免被清零覆盖。
            auto& state = states_[static_cast<std::size_t>(index)];
            state.localized = located;
            state.recognizedAll = usable;
            state.cells = tile.cells;
            state.recognized = tile.recognized;
            state.confidence = tile.confidence;
            state.reason = reason;
            // 一次性几何快照：打印两张 Tag 的中心与重建出的四边形，
            // 用于从数值上判断标签是对角还是同边摆放。
            static bool dumpedGeometry = false;
            if (located && !dumpedGeometry) {
                dumpedGeometry = true;
                const auto center = [&](int id) {
                    cv::Point2f sum(0.f, 0.f);
                    for (const auto& q : markers.corners[static_cast<std::size_t>(
                             std::find(markers.ids.begin(), markers.ids.end(), id) - markers.ids.begin())])
                        sum += q;
                    return sum * 0.25f;
                };
                std::cerr << "[sudoku] geom tag" << tagA << "=(" << center(tagA).x << ',' << center(tagA).y
                          << ") tag" << tagB << "=(" << center(tagB).x << ',' << center(tagB).y << ") quad=";
                for (const auto& q : tile.corners)
                    std::cerr << '(' << q.x << ',' << q.y << ')';
                std::cerr << '\n';
            }
            if (done) confirmed.push_back(*done);
            // 首次定位成功的块存一份诊断图：矫正整块、九格原图、九格归一化字形。
            if (located && !dumpDir_.empty() && !dumped_[static_cast<std::size_t>(index)]) {
                dumped_[static_cast<std::size_t>(index)] = true;
                const auto prefix = dumpDir_ + "/tile" + std::to_string(index);
                cv::imwrite(prefix + "_rect.png", tile.rectified);
                for (int r = 0; r < 3; ++r) for (int col = 0; col < 3; ++col) {
                    const auto name = prefix + "_cell" + std::to_string(r) + std::to_string(col);
                    cv::imwrite(name + ".png", cropCell(tile.rectified, r, col, c));
                    cv::imwrite(name + "_glyph.png", normalizeGlyph(cropCell(tile.rectified, r, col, c), c));
                }
            }
        }
        return confirmed;
    }

    // 单块版本，保留给只需要某一块的调用方。
    bool read(const cv::Mat& bgr, int index, Grid3& cells, const Config& c = {}) {
        if (index < 0 || index > 3) return false;
        for (const auto& tile : readAll(bgr, c)) {
            if (tile.index == static_cast<std::uint8_t>(index)) { cells = tile.cells; return true; }
        }
        return false;
    }

    // 清空确认与显示状态；换会话或开始新一轮时调用。
    void reset() { for (auto& state : states_) state = State{}; }

    int confirmationFrames() const { return confirmationFrames_; }
    const State& state(int index) const { return states_[static_cast<std::size_t>(index)]; }

    // 把首次定位到的子块矫正图和九格原图、归一化字形导出到目录，便于对照调参。
    // 每块只导出一次，避免写盘拖慢实时运行。
    void setDumpDir(const std::string& dir) { dumpDir_ = dir; }

    // 最近一帧检测到的 Tag 编号；空表示这一帧没看到任何 36h11 标签。
    const std::vector<int>& lastIds() const { return lastIds_; }
    // 与 lastIds() 对应的标签平均边长（像素），用于判断是否太小。
    const std::vector<float>& lastSizes() const { return lastSizes_; }

    // 四块都已确认时拼成 6×6 题面；否则返回 false，不输出半张题面。
    bool confirmedBoard(Grid6& full) const {
        full.fill(0);
        for (int tile = 0; tile < 4; ++tile) {
            const auto& s = states_[static_cast<std::size_t>(tile)];
            if (!s.confirmed) return false;
            const int baseRow = tile >= 2 ? 3 : 0;
            const int baseCol = tile % 2 == 1 ? 3 : 0;
            // 用 last（即通过确认的那份格值）拼板，避免只调用 observe 时 cells 未填。
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c)
                full[(baseRow + r) * 6 + baseCol + c] = s.last[r * 3 + c];
        }
        return true;
    }

    // 一行九格转成文本：0 显示 '.'，未识别显示 '?'。
    static std::string cellsText(const State& s) {
        std::string text;
        for (int i = 0; i < 9; ++i) {
            const auto slot = static_cast<std::size_t>(i);
            if (!s.recognized[slot]) text += '?';
            else text += s.cells[slot] == 0 ? '.' : static_cast<char>('0' + s.cells[slot]);
            if (i != 8) text += ' ';
        }
        return text;
    }

    // 状态签名用于"只在变化时打印"，避免每帧刷屏。原因也参与比较，
    // 这样"从缺 Tag 变成几何被拒"这类变化也会重新打印一次。
    std::string signature(int index) const {
        const auto& s = states_[static_cast<std::size_t>(index)];
        return std::string(s.localized ? "L" : "-") + (s.recognizedAll ? "R" : "-") +
               (s.confirmed ? "C" : "-") + '|' + cellsText(s) + '|' + s.reason;
    }

private:
    // 复用已缓存模板做整块识别，避免每帧重建 18 张模板。
    bool recognizeGridWith(TileObservation& tile, const Config& c) {
        if (!tile.localized || tile.rectified.empty()) return false;
        int good = 0;
        cv::Rect grid;
        bool haveGrid = detectGridRect(tile.rectified, grid);
        // 无格线的板子：没有线可提取，但九个数字本身构成一块墨迹区域。
        // 用整块墨迹的外接框当九格范围，比固定三等分更贴合真实排布。
        if (!haveGrid) {
            const cv::Mat probe = tileInkMask(tile.rectified, c, false);
            if (!probe.empty()) {
                std::vector<cv::Point> inkPoints;
                cv::findNonZero(probe, inkPoints);
                if (inkPoints.size() > 20) {
                    const cv::Rect box = cv::boundingRect(inkPoints);
                    const double area = static_cast<double>(box.area()) /
                                        static_cast<double>(tile.rectified.total());
                    // 太小说明只看到零星噪点；太大说明把边缘阴影也算进来了。
                    if (area >= 0.35 && area <= 0.98) { grid = box; haveGrid = true; }
                }
            }
        }
        tile.gridFound = haveGrid;
        tile.gridRect = grid;
        // 先在整块矫正图上去掉贯穿的格线，再按格切掩膜识别：
        // 格线贴在格子边缘，不去掉会让空白格也被判成数字。
        const cv::Mat ink = tileInkMask(tile.rectified, c);
        if (ink.empty()) return false;
        for (int r = 0; r < 3; ++r) for (int col = 0; col < 3; ++col) {
            const int slot = r * 3 + col;
            const auto cellMask = haveGrid ? cropCellIn(ink, grid, r, col, c)
                                           : cropCell(ink, r, col, c);
            double score = 0;
            const auto value = recognizeCellMask(cellMask, c, templates_, score);
            tile.cells[slot] = value <= 6 ? value : 0;
            tile.recognized[slot] = value != 255;
            tile.cellConfidence[slot] = score;
            good += tile.recognized[slot];
        }
        tile.confidence = good / 9.0;
        tile.recognizedAll = good == 9;
        return tile.recognizedAll;
    }

    int confirmationFrames_;
    std::array<State, 4> states_{};
    std::array<std::vector<cv::Mat>, 7> templates_;
    std::vector<int> lastIds_;
    std::vector<float> lastSizes_;
    std::string dumpDir_;
    std::array<bool, 4> dumped_{};
};

} // namespace sudoku
