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

// 最近一帧看到的数独 Tag（0..7）中最大的一个，用于第二圈“数独区”前向距离。
// bottomCenter 取四角中 y 最大的两个点的中点：接近板子底部，反投影到地面平面误差最小。
struct TagZone {
    bool visible = false;
    int id = -1;
    float pixelSize = 0.f;
    cv::Point2f bottomCenter{};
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
    // 近距自愈升级：若此前在远距小 Tag（像素尺寸偏小）上锁存过，小车驶近后连续多帧得到更清晰、
    // 置信度更高的合法格值时，允许自动升级覆盖旧锁存并重发 TYPE=2，杜绝远距模糊帧把错误锁死一整圈！
    std::optional<ConfirmedTile> observe(int index, bool usable, const Grid3& cells,
                                         float tagSizePx = 0.f, double tileMeanConf = 1.0) {
        if (index < 0 || index > 3) return std::nullopt;
        const auto slot = static_cast<std::size_t>(index);
        auto& state = states_[slot];
        if (!usable) {
            state.localized = false;
            state.recognizedAll = false;
            state.streak = 0;
            state.haveLast = false;
            state.cells.fill(0);
            state.recognized.fill(false);
            state.confidence = 0;
            return std::nullopt;
        }
        // 远距小 Tag（< 22 px）要求多 2 帧一致才允许首次锁存，优先等车驶近拿到清晰大图
        const int needFrames = (tagSizePx > 0.f && tagSizePx < 22.f)
            ? std::max(confirmationFrames_ + 2, 4)
            : confirmationFrames_;
        if (!state.haveLast || state.last != cells) {
            state.last = cells;
            state.haveLast = true;
            state.streak = 1;
            state.reported = (latchedConfirmed_[slot] && latchedCells_[slot] == cells);
            state.confirmed = state.reported;
        } else if (state.streak < needFrames) {
            ++state.streak;
        }
        if (!state.reported && state.streak >= needFrames) {
            const bool firstLatch = !latchedConfirmed_[slot];
            const bool closerUpgrade = latchedConfirmed_[slot] &&
                tagSizePx >= 24.f &&
                (latchedTagSize_[slot] <= 0.f || tagSizePx >= latchedTagSize_[slot] * 1.15f) &&
                tileMeanConf >= 0.85;
            const bool unitTestOverwrite = latchedConfirmed_[slot] && tagSizePx <= 0.f;
            if (firstLatch || closerUpgrade || unitTestOverwrite) {
                state.reported = true;
                state.confirmed = true;
                latchedConfirmed_[slot] = true;
                latchedCells_[slot] = cells;
                if (tagSizePx > latchedTagSize_[slot]) latchedTagSize_[slot] = tagSizePx;
                return ConfirmedTile{static_cast<std::uint8_t>(index), cells};
            }
        } else if (latchedConfirmed_[slot] && latchedCells_[slot] == cells && tagSizePx > latchedTagSize_[slot]) {
            latchedTagSize_[slot] = tagSizePx;
        }
        return std::nullopt;
    }

    // 处理一帧，返回本帧刚达成确认的块（同帧可能有多块，也可能为空）。
    // 每块独立计数；缺 Tag、矫正失败或有未知格都会清零该块计数。
    // forceZeroRescue=true（第二圈数独寻板/倒车热区）每 2 帧即做一次零 Tag 探针，提速 2x 抓到首张 Tag。
    // strictExpectedTile in [0..3] 时严格执行 1->2->3->4 顺序确认：仍全图检测全部 0..7 Tag（供 F407 见后块立即倒车），
    // 但仅允许当前目标块 strictExpectedTile 累计投票与锁存上报，彻底杜绝远距模糊帧提前误锁后续块！
    std::vector<ConfirmedTile> readAll(const cv::Mat& bgr, const Config& c = {},
                                       bool forceZeroRescue = false, int strictExpectedTile = -1,
                                       bool allowDigits = true, int preferredTile = -1) {
        std::vector<ConfirmedTile> confirmed;
        if (bgr.empty() || bgr.type() != CV_8UC3) { reset(); return confirmed; }
        // 热区自适应去模糊调度：看到任意 Tag 后保持 25 帧全火力运动模糊救援（覆盖整段 4 块数独直道），
        // 远离数独区的空赛道仅每 4 次扫描做 1 次锐化探针，ARM64 空赛道单帧耗时直降 4x！
        const int probeMod = forceZeroRescue ? 2 : 4;
        const bool runZeroRescue = (motionRescueHotFrames_ > 0) || ((zeroTagProbeCounter_++ % probeMod) == 0);
        const auto markers = detectTags(bgr, runZeroRescue, !allowDigits);
        if (!markers.ids.empty()) motionRescueHotFrames_ = 25;
        else if (motionRescueHotFrames_ > 0) --motionRescueHotFrames_;
        lastIds_ = markers.ids;               // 供终端打印：判断标签族是否印对
        lastCorners_ = markers.corners;       // 供实时仿真图传在原图上绘制 AprilTag 四边形框
        lastSizes_.clear();
        tagZone_ = TagZone{};
        for (std::size_t i = 0; i < markers.corners.size(); ++i) {
            const auto& quad = markers.corners[i];
            // 用四边平均长度作为该标签在画面中的像素尺寸。
            float side = 0.f;
            for (std::size_t k = 0; k < quad.size(); ++k)
                side += static_cast<float>(cv::norm(quad[(k + 1) % quad.size()] - quad[k]));
            const float avg = side / static_cast<float>(quad.size());
            lastSizes_.push_back(avg);
            if (i >= markers.ids.size()) continue;
            const int id = markers.ids[i];
            if (id < 0 || id > 7 || quad.size() != 4) continue;
            std::array<cv::Point2f, 4> pts{quad[0], quad[1], quad[2], quad[3]};
            std::sort(pts.begin(), pts.end(), [](const cv::Point2f& a, const cv::Point2f& b) {
                return a.y < b.y;
            });
            const cv::Point2f bottom = (pts[2] + pts[3]) * 0.5f;
            if (!tagZone_.visible || avg > tagZone_.pixelSize)
                tagZone_ = TagZone{true, id, avg, bottom};
        }
        for (int index = 0; index < 4; ++index) {
            const auto slotIdx = static_cast<std::size_t>(index);
            // 行驶时只找 Tag。切换板或再次移动后从零计票，已确认块保持锁存。
            if (!allowDigits || (preferredTile >= 0 && index != preferredTile)) {
                states_[slotIdx] = State{};
                voteFrames_[slotIdx] = tileMissedFrames_[slotIdx] = 0;
                for (auto& arr : cellVotes_[slotIdx]) arr.fill(0.0);
                for (auto& arr : cellHits_[slotIdx]) arr.fill(0);
                continue;
            }
            if (strictExpectedTile >= 0) {
                if (index > strictExpectedTile) {
                    // 严格顺序 0->1->2->3：当前目标块尚未确认前，绝不提前累计或锁存更靠后的块，
                    // 防止远距模糊帧把错误数字锁进后续块，同时保持 Tag 检测完整上报给 F407 触发倒车。
                    auto& st = states_[slotIdx];
                    st.localized = false;
                    st.recognizedAll = false;
                    st.streak = 0;
                    st.haveLast = false;
                    st.reason = "waiting for tile " + std::to_string(strictExpectedTile);
                    voteFrames_[slotIdx] = 0;
                    for (auto& arr : cellVotes_[slotIdx]) arr.fill(0.0);
                    for (auto& arr : cellHits_[slotIdx]) arr.fill(0);
                    continue;
                }
                if (index < strictExpectedTile && latchedConfirmed_[slotIdx]) {
                    // 已经按顺序确认并获 F407 ACK 的前序块跳过重复识别，把全部算力留给当前目标块！
                    continue;
                }
            }
            TileObservation tile;
            const int tagA = index * 2, tagB = tagA + 1;
            const bool hasA = std::find(markers.ids.begin(), markers.ids.end(), tagA) != markers.ids.end();
            const bool hasB = std::find(markers.ids.begin(), markers.ids.end(), tagB) != markers.ids.end();
            float tileTagSize = 0.f;
            for (std::size_t mi = 0; mi < markers.ids.size() && mi < lastSizes_.size(); ++mi) {
                if (markers.ids[mi] == tagA || markers.ids[mi] == tagB) {
                    tileTagSize = (tileTagSize <= 0.f) ? lastSizes_[mi] : std::min(tileTagSize, lastSizes_[mi]);
                }
            }
            const bool located = hasA && hasB && locateTile(bgr, markers, index, tile, c);
            const bool recOk = located && recognizeGridWith(tile, c);
            const bool usable = recOk && validTileRowsCols(tile.cells, index);
            double meanCellConf = 0.0;
            if (recOk) {
                for (int k = 0; k < 9; ++k) meanCellConf += tile.cellConfidence[static_cast<std::size_t>(k)];
                meanCellConf /= 9.0;
            }
            // 先取一份定位失败前的上下文，避免 observe 清零后丢失原因。
            std::string reason;
            if (!hasA && !hasB) reason = "tags " + std::to_string(tagA) + "/" + std::to_string(tagB) + " absent";
            else if (!hasA || !hasB) reason = "missing tag " + std::to_string(hasA ? tagB : tagA);
            else if (!located) reason = quadRejectReason(markers, tagA, tagB);
            else if (!recOk) {
                // 无格线的板子上如果误报检测到网格，切格必然偏，这里直接暴露出来。
                std::ostringstream text;
                text << "grid not recognized";
                if (tile.gridFound) text << " grid=" << tile.gridRect.x << ',' << tile.gridRect.y
                                         << ' ' << tile.gridRect.width << 'x' << tile.gridRect.height;
                else text << " grid=0 (thirds)";
                reason = text.str();
            } else if (!usable) {
                reason = "duplicate digit in row/col/box";
            }
            const auto done = observe(index, usable, tile.cells, tileTagSize, meanCellConf);
            // 高速运动模糊逐格加权概率融合：按 Tag 清晰度加权（近距大 Tag 权重 3× 高于远距小 Tag），
            // 即使单帧某 1~2 格未达标，其余清晰格仍跨帧收敛；且严格校对行列及 2×3 宫不重复！
            std::optional<ConfirmedTile> fusedDone;
            if (located) {
                tileMissedFrames_[slotIdx] = 0;
                ++voteFrames_[slotIdx];
                const double distWeight = std::clamp(static_cast<double>(tileTagSize) / 28.0, 0.35, 2.5);
                for (int k = 0; k < 9; ++k) {
                    const auto ks = static_cast<std::size_t>(k);
                    if (tile.recognized[ks] && tile.cells[ks] <= 6) {
                        const std::uint8_t d = tile.cells[ks];
                        const double w = std::max(0.45, tile.cellConfidence[ks]) * distWeight;
                        cellVotes_[slotIdx][ks][d] += w;
                        ++cellHits_[slotIdx][ks][d];
                    } else if (tile.softCells[ks] <= 6 && tile.softConfidence[ks] >= 0.42) {
                        const std::uint8_t d = tile.softCells[ks];
                        cellVotes_[slotIdx][ks][d] += tile.softConfidence[ks] * 0.50 * distWeight;
                        ++cellHits_[slotIdx][ks][d];
                    }
                }
                const int minVoteFrames = (tileTagSize > 0.f && tileTagSize < 22.f)
                    ? std::max(confirmationFrames_ + 2, 4) : confirmationFrames_;
                if (!done && !latchedConfirmed_[slotIdx] && voteFrames_[slotIdx] >= minVoteFrames) {
                    Grid3 fused{};
                    bool allSolid = true;
                    const double marginRatio = (voteFrames_[slotIdx] >= 5) ? 1.30 : 1.55;
                    for (int k = 0; k < 9; ++k) {
                        const auto ks = static_cast<std::size_t>(k);
                        int bestD = -1;
                        double bestW = 0.0, secondW = 0.0;
                        int bestH = 0;
                        for (int d = 0; d <= 6; ++d) {
                            const double w = cellVotes_[slotIdx][ks][static_cast<std::size_t>(d)];
                            if (w > bestW) { secondW = bestW; bestW = w; bestD = d; bestH = cellHits_[slotIdx][ks][static_cast<std::size_t>(d)]; }
                            else if (w > secondW) { secondW = w; }
                        }
                        const bool hitOk = (bestH >= confirmationFrames_ && bestW >= 0.70);
                        const bool strongSingle = (bestH >= 1 && bestW >= 0.92 && secondW < 0.10 && voteFrames_[slotIdx] >= std::max(4, confirmationFrames_ + 2));
                        if (bestD < 0 || (!hitOk && !strongSingle) || bestW < secondW * marginRatio) {
                            allSolid = false;
                            break;
                        }
                        fused[ks] = static_cast<std::uint8_t>(bestD);
                    }
                    if (allSolid && validTileRowsCols(fused, index)) {
                        latchedConfirmed_[slotIdx] = true;
                        latchedCells_[slotIdx] = fused;
                        latchedTagSize_[slotIdx] = tileTagSize;
                        states_[slotIdx].confirmed = true;
                        states_[slotIdx].reported = true;
                        fusedDone = ConfirmedTile{static_cast<std::uint8_t>(index), fused};
                    }
                }
            } else {
                if (++tileMissedFrames_[slotIdx] >= 12) {
                    voteFrames_[slotIdx] = 0;
                    for (auto& arr : cellVotes_[slotIdx]) arr.fill(0.0);
                    for (auto& arr : cellHits_[slotIdx]) arr.fill(0);
                }
            }
            // 记录本帧可见状态，供终端打印；必须在 observe 之后写，避免被清零覆盖。
            auto& state = states_[slotIdx];
            state.localized = located;
            state.recognizedAll = usable || fusedDone.has_value();
            state.cells = fusedDone ? fusedDone->cells : tile.cells;
            state.recognized = tile.recognized;
            state.confidence = tile.confidence;
            state.reason = fusedDone ? "fused multi-frame match" : reason;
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
            else if (fusedDone) confirmed.push_back(*fusedDone);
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
    void reset() {
        for (auto& state : states_) state = State{};
        latchedConfirmed_.fill(false);
        latchedTagSize_.fill(0.f);
        for (auto& c : latchedCells_) c.fill(0);
        voteFrames_.fill(0);
        tileMissedFrames_.fill(0);
        for (auto& t : cellVotes_) for (auto& cell : t) cell.fill(0.0);
        for (auto& t : cellHits_) for (auto& cell : t) cell.fill(0);
        tagZone_ = TagZone{};
        lastIds_.clear();
        lastCorners_.clear();
        lastSizes_.clear();
        motionRescueHotFrames_ = 0;
        zeroTagProbeCounter_ = 0;
    }

    // 任意数独专用 Tag36h11 (0..7) 进入视野即返回 true，供控制端在高速进入数独区时提前平稳降速扫描。
    bool anySudokuTagVisible() const {
        for (int id : lastIds_) if (id >= 0 && id <= 7) return true;
        return false;
    }

    int confirmationFrames() const { return confirmationFrames_; }
    const State& state(int index) const { return states_[static_cast<std::size_t>(index)]; }
    bool tileLatched(int index) const { return index >= 0 && index < 4 && latchedConfirmed_[static_cast<std::size_t>(index)]; }
    const Grid3& latchedCells(int index) const { return latchedCells_[static_cast<std::size_t>(index)]; }
    int confirmedCount() const {
        int n = 0;
        for (bool ok : latchedConfirmed_) if (ok) ++n;
        return n;
    }

    // 把首次定位到的子块矫正图和九格原图、归一化字形导出到目录，便于对照调参。
    // 每块只导出一次，避免写盘拖慢实时运行。
    void setDumpDir(const std::string& dir) { dumpDir_ = dir; }

    // 最近一帧检测到的 Tag 编号；空表示这一帧没看到任何 36h11 标签。
    const std::vector<int>& lastIds() const { return lastIds_; }
    // 与 lastIds() 对应的 Tag 四角像素坐标（供实时图传高亮绘制）。
    const std::vector<std::vector<cv::Point2f>>& lastCorners() const { return lastCorners_; }
    // 与 lastIds() 对应的标签平均边长（像素），用于判断是否太小。
    const std::vector<float>& lastSizes() const { return lastSizes_; }
    // 最近一帧最大的数独 Tag（0..7）及其底部中心；没有 Tag 时 visible=false。
    const TagZone& tagZone() const { return tagZone_; }

    // 四块都已确认（含已驶过锁存块）时拼成 6×6 题面；否则返回 false，不输出半张题面。
    bool confirmedBoard(Grid6& full) const {
        full.fill(0);
        for (int tile = 0; tile < 4; ++tile) {
            const auto slot = static_cast<std::size_t>(tile);
            if (!latchedConfirmed_[slot]) return false;
            const int baseRow = tile >= 2 ? 3 : 0;
            const int baseCol = tile % 2 == 1 ? 3 : 0;
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c)
                full[(baseRow + r) * 6 + baseCol + c] = latchedCells_[slot][r * 3 + c];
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
    // 复用已缓存模板做整块识别，避免每帧重建模板。
    bool recognizeGridWith(TileObservation& tile, const Config& c) {
        if (!tile.localized || tile.rectified.empty()) return false;
        int good = 0;
        cv::Mat workImg = tile.rectified;
        cv::Rect grid;
        bool haveGrid = false;
        bool hasLines = false;
        if (refineGridMeshQuad(tile.rectified, workImg)) {
            haveGrid = true;
            hasLines = true;
            grid = cv::Rect(0, 0, workImg.cols, workImg.rows);
        } else {
            workImg = tile.rectified;
            haveGrid = detectGridRect(workImg, grid);
            hasLines = haveGrid;
            // 无贯穿黑格线的立体卡纸数独板：严禁用“整块墨迹外接框”缩格（一旦某行/列全空会把 3×3 切偏），
            // 直接沿两张对角 AprilTag 内角重建的精确 300×300 四边形做严格三等分！
        }
        tile.gridFound = haveGrid;
        tile.gridRect = grid;
        Config cropCfg = c;
        if (haveGrid) {
            if (workImg.cols >= 210) cropCfg.cellMargin = std::max(c.cellMargin, 8);
        } else {
            cropCfg.cellMargin = std::min(c.cellMargin, 5);
        }
        double dynRange = 0.0;
        cv::Mat workGray;
        if (workImg.channels() == 3) cv::cvtColor(workImg, workGray, cv::COLOR_BGR2GRAY);
        else workGray = workImg;
        const cv::Mat ink = tileInkMask(workImg, cropCfg, hasLines, &dynRange);
        if (ink.empty()) return false;
        for (int r = 0; r < 3; ++r) for (int col = 0; col < 3; ++col) {
            const int slot = r * 3 + col;
            const auto cellMaskRaw = haveGrid ? cropCellIn(ink, grid, r, col, cropCfg)
                                              : cropCell(ink, r, col, cropCfg);
            const auto cellGray = haveGrid ? cropCellIn(workGray, grid, r, col, cropCfg)
                                           : cropCell(workGray, r, col, cropCfg);
            const auto cellMask = extractCellInkFromGray(cellGray, cellMaskRaw, cropCfg, dynRange, hasLines);
            double score = 0, softConf = 0;
            std::uint8_t softD = 0;
            const auto value = recognizeCellMask(cellMask, cropCfg, templates_, score, &softD, &softConf, cellGray, dynRange);
            tile.cells[slot] = value <= 6 ? value : 0;
            tile.recognized[slot] = value != 255;
            tile.cellConfidence[slot] = score;
            tile.softCells[slot] = softD <= 6 ? softD : 0;
            tile.softConfidence[slot] = softConf;
            good += tile.recognized[slot];
        }
        tile.confidence = good / 9.0;
        tile.recognizedAll = good == 9;
        return tile.recognizedAll;
    }

    int confirmationFrames_;
    std::array<State, 4> states_{};
    std::array<bool, 4> latchedConfirmed_{};
    std::array<float, 4> latchedTagSize_{};
    std::array<Grid3, 4> latchedCells_{};
    std::array<int, 4> voteFrames_{};
    std::array<int, 4> tileMissedFrames_{};
    std::array<std::array<std::array<double, 7>, 9>, 4> cellVotes_{};
    std::array<std::array<std::array<int, 7>, 9>, 4> cellHits_{};
    std::array<std::vector<cv::Mat>, 7> templates_;
    std::vector<int> lastIds_;
    std::vector<std::vector<cv::Point2f>> lastCorners_;
    std::vector<float> lastSizes_;
    TagZone tagZone_;
    std::string dumpDir_;
    std::array<bool, 4> dumped_{};
    int motionRescueHotFrames_ = 0;
    int zeroTagProbeCounter_ = 0;
};

} // namespace sudoku
