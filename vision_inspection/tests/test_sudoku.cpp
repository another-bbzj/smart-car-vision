#include "sudoku.hpp"
#include "sudoku_reader.hpp"
#include "vision_link.hpp"
#include <iostream>
#include <stdexcept>

void check(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); std::cout << "PASS: " << message << '\n'; }

cv::Mat makeTile(const sudoku::Grid3& cells) {
    cv::Mat img(300,300,CV_8UC3,cv::Scalar(255,255,255));
    for (int i=0;i<=3;++i) { cv::line(img,{i*100,0},{i*100,299},cv::Scalar(0,0,0),2); cv::line(img,{0,i*100},{299,i*100},cv::Scalar(0,0,0),2); }
    for (int r=0;r<3;++r) for(int c=0;c<3;++c) if(cells[r*3+c]) {
        const std::string text(1, static_cast<char>('0'+cells[r*3+c]));
        int baseline = 0;
        const auto size = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 1.4, 2, &baseline);
        cv::putText(img, text, {c*100+(100-size.width)/2,r*100+(100+size.height)/2},
                    cv::FONT_HERSHEY_SIMPLEX, 1.4, cv::Scalar(0,0,0), 2, cv::LINE_AA);
    }
    return img;
}

int main() {
    try {
        sudoku::Grid6 grid = {1,2,3,4,5,6,4,5,6,1,2,3,2,3,4,5,6,1,5,6,1,2,3,4,3,4,5,6,1,2,6,1,2,3,4,5};
        auto solved = grid;
        check(sudoku::solve(solved), "valid 6x6 puzzle solver returns a solution");
        for (const auto x : solved) check(x >= 1 && x <= 6, "solution contains only digits 1..6");
        sudoku::Grid6 bad{}; bad[0]=1; bad[1]=1;
        check(!sudoku::solve(bad), "contradictory givens are rejected");
        std::array<sudoku::TileObservation,4> tiles{};
        for (int t=0;t<4;++t) { tiles[t].tileIndex=t; tiles[t].recognizedAll=true; for(int i=0;i<9;++i) tiles[t].cells[i]=static_cast<std::uint8_t>((t*3+i)%6+1); }
        sudoku::Grid6 merged{};
        check(sudoku::mergeTiles(tiles, merged), "four 3x3 tiles merge into 6x6 positions");
        check(merged[0] == 1 && merged[3] == 4 && merged[18] == 1 && merged[21] == 4,
              "tile order maps upper/lower and left/right quadrants");
        const sudoku::Grid3 templateCells = {1,2,3,4,5,6,0,1,0};
        auto image = makeTile(templateCells);
        sudoku::TileObservation tile; tile.tileIndex=0; tile.rectified=image; tile.localized=true;
        const bool allRecognized = sudoku::recognizeGrid(tile);
        check(allRecognized, "default template matcher recognizes generated 1..6 digits and blanks");
        if (tile.cells != templateCells) { std::cerr << "expected:"; for (auto v : templateCells) std::cerr << ' ' << int(v); std::cerr << " actual:"; for (auto v : tile.cells) std::cerr << ' ' << int(v); std::cerr << '\n'; }
        check(tile.cells == templateCells, "template matcher returns the generated 3x3 values");
        sudoku::Config noisyConfig;
        noisyConfig.minScoreMargin = 0.01;
        sudoku::TileObservation noisy; noisy.tileIndex = 0; noisy.rectified = makeTile(templateCells); noisy.localized = true;
        for (int r=0;r<3;++r) for(int c=0;c<3;++c) if(templateCells[r*3+c]) {
            const std::string text(1, static_cast<char>('0'+templateCells[r*3+c]));
            cv::rectangle(noisy.rectified, cv::Rect(c*100+4,r*100+4,92,92), cv::Scalar(255,255,255), cv::FILLED);
            cv::putText(noisy.rectified, text, {c*100+34,r*100+72}, cv::FONT_HERSHEY_SIMPLEX, 1.3, cv::Scalar(0,0,0), 3, cv::LINE_AA);
        }
        const bool noisyOk = sudoku::recognizeGrid(noisy, noisyConfig);
        if (!noisyOk) { std::cerr << "noisy:"; for (auto v : noisy.cells) std::cerr << ' ' << int(v); std::cerr << " scores:"; for (auto v : noisy.cellConfidence) std::cerr << ' ' << v; std::cerr << '\n'; }
        check(noisyOk && noisy.cells == templateCells, "template matcher tolerates small glyph scale and stroke changes");
        cv::Mat tagScene(500, 500, CV_8UC3, cv::Scalar(255,255,255));
        const auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
        const auto drawTag = [&](int id, int px, cv::Mat& image) {
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
            cv::aruco::generateImageMarker(dict, id, px, image, 1);
#else
            cv::aruco::drawMarker(dict, id, px, image, 1);
#endif
        };
        cv::Mat tag0, tag1;
        drawTag(0, 80, tag0);
        drawTag(1, 80, tag1);
        cv::cvtColor(tag0, tag0, cv::COLOR_GRAY2BGR); cv::cvtColor(tag1, tag1, cv::COLOR_GRAY2BGR);
        tag0.copyTo(tagScene(cv::Rect(40,40,80,80))); tag1.copyTo(tagScene(cv::Rect(380,380,80,80)));
        sudoku::TileObservation located;
        check(sudoku::locateTile(tagScene, 0, located) && located.tagTopLeft == 0 && located.tagBottomRight == 1 && !located.rectified.empty(),
              "AprilTag 36h11 pair locates and rectifies tile 0");

        // 实物上两张标签可能反向印刷（右下那张转 180°）：此时在 A 的坐标系里
        // B 落在 -u/-v 方向，旧实现会算出负宽高并拒掉整块。
        {
            const std::array<cv::Point2f, 4> a{{cv::Point2f(100, 100), cv::Point2f(160, 100),
                                                cv::Point2f(160, 160), cv::Point2f(100, 160)}};
            // B 的角点顺序相对 A 旋转 180°（从右下角开始逆序），位置仍在右下方。
            const std::array<cv::Point2f, 4> b{{cv::Point2f(660, 660), cv::Point2f(600, 660),
                                                cv::Point2f(600, 600), cv::Point2f(660, 600)}};
            std::array<cv::Point2f, 4> quad{};
            float w = 0.f, h = 0.f, ratio = 0.f;
            check(sudoku::buildTileQuad(a, b, quad, &w, &h, &ratio),
                  "reversed tag orientation still builds a tile quad");
            check(w > 0.f && h > 0.f && ratio > 0.5f && ratio < 2.0f,
                  "reversed orientation yields positive extents and a square ratio");
            // Tag 在数字区外侧：四边形应缩到两 Tag 内角之间，不再覆盖 Tag 本身。
            check(quad[0].x >= 158.f && quad[0].y >= 158.f && quad[2].x <= 602.f && quad[2].y <= 602.f,
                  "quad uses tag inner corners so tags stay outside the digit area");
        }

        // 端到端：Tag 在对角 + 贯穿格线 + 九个数字，必须逐格读对。
        // 这条用例专门防"用 minAreaRect 把对角两 Tag 框成窄斜条"的回归：
        // 一旦退化，矫正图会被压扁、格线检测失败、九格全部误判。
        {
            cv::Mat board(860, 860, CV_8UC3, cv::Scalar(255, 255, 255));
            cv::Mat m4, m5;
            drawTag(4, 100, m4);
            drawTag(5, 100, m5);
            cv::cvtColor(m4, m4, cv::COLOR_GRAY2BGR);
            cv::cvtColor(m5, m5, cv::COLOR_GRAY2BGR);
            m4.copyTo(board(cv::Rect(40, 40, 100, 100)));
            m5.copyTo(board(cv::Rect(720, 720, 100, 100)));
            const int g0 = 220, g1 = 640, step = (g1 - g0) / 3;
            for (int i = 0; i <= 3; ++i) {
                const int p = g0 + i * step;
                cv::line(board, {p, g0}, {p, g1}, cv::Scalar(0, 0, 0), 4);
                cv::line(board, {g0, p}, {g1, p}, cv::Scalar(0, 0, 0), 4);
            }
            const char* want[3][3] = {{"1","2","3"},{"4","5","6"},{"2","4","1"}};
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c)
                cv::putText(board, want[r][c],
                            {g0 + c * step + step / 2 - 18, g0 + r * step + step / 2 + 25},
                            cv::FONT_HERSHEY_SIMPLEX, 1.5, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);

            sudoku::TileObservation full;
            const sudoku::Config cfg;
            check(sudoku::locateTile(board, 2, full, cfg), "synthetic board with tags 4/5 locates as tile 2");
            // 四边形必须是规整子块，不能是 minAreaRect 得到的窄斜条。
            const float edge0 = static_cast<float>(cv::norm(full.corners[1] - full.corners[0]));
            const float edge1 = static_cast<float>(cv::norm(full.corners[3] - full.corners[0]));
            const float edge2 = static_cast<float>(cv::norm(full.corners[2] - full.corners[1]));
            const float edge3 = static_cast<float>(cv::norm(full.corners[2] - full.corners[3]));
            const float minEdge = std::min(std::min(edge0, edge1), std::min(edge2, edge3));
            const float maxEdge = std::max(std::max(edge0, edge1), std::max(edge2, edge3));
            check(maxEdge > 0.f && maxEdge / minEdge < 1.5f,
                  "tile quad from two diagonal tags is a proper rectangle, not a thin strip");

            cv::Rect gridRect;
            check(sudoku::detectGridRect(full.rectified, gridRect),
                  "grid lines are located inside the rectified tile");

            check(sudoku::recognizeGrid(full, cfg), "all nine cells of the synthetic board are recognized");
            bool allCorrect = true;
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c)
                if (full.cells[r * 3 + c] != static_cast<std::uint8_t>(want[r][c][0] - '0')) allCorrect = false;
            if (!allCorrect) {
                std::cerr << "got:";
                for (int r = 0; r < 3; ++r) { std::cerr << " |"; for (int c = 0; c < 3; ++c)
                    std::cerr << ' ' << int(full.cells[r * 3 + c]); }
                std::cerr << '\n';
            }
            check(allCorrect, "end-to-end tile recognition returns the exact given digits");
        }
        check(sudoku::recognizeGrid(tile, {}, [](const cv::Mat&, int r, int c) { return static_cast<std::uint8_t>((r*3+c)%6+1); }),
              "recognizer callback fills all nine cells");
        check(tile.cells[8] == 3, "recognizer callback receives row and column");
        const std::array<std::uint8_t,9> cells = {1,0,2,0,3,0,4,0,5};
        const auto frame = vision_link::encodeTile(1, 123, 0, 2, cells);
        check(frame.size() == 26 && frame[3] == vision_link::kTypeSudokuTile && frame[14] == 2 && frame[15] == 1,
              "TYPE=2 frame contains tile index and first cell");
        bool rejected=false; try { auto x=cells; x[0]=7; (void)vision_link::encodeTile(1,123,0,2,x); } catch (...) { rejected=true; }
        check(rejected, "TYPE=2 rejects cell values above 6");
        // 数独读取器：连续两帧一致才算确认，单帧不确认，格值变化要重新确认。
        {
            sudoku::TileReader reader(2);
            const sudoku::Grid3 a = {1,2,3,0,4,0,5,6,0};
            sudoku::Grid3 b = a; b[3] = 4;
            check(!reader.observe(0, true, a), "first frame of a tile is not confirmed");
            const auto first = reader.observe(0, true, a);
            check(first && first->index == 0 && first->cells == a,
                  "two identical frames confirm the tile once");
            check(!reader.observe(0, true, a), "an already confirmed result is not repeated");
            check(!reader.observe(0, true, b), "a changed digit restarts confirmation");
            check(reader.observe(0, true, b).has_value(), "changed tile confirms after two identical frames");
            check(!reader.observe(1, true, a), "tiles confirm independently");
            check(!reader.observe(2, false, a), "unusable frame never confirms");
            check(!reader.observe(2, true, a), "unusable frame clears the streak");
            check(reader.observe(2, true, a).has_value(), "tile needs a fresh pair after an unusable frame");
            check(!reader.observe(3, true, a), "tile 3 starts on its own first frame");
            reader.reset();
            check(!reader.observe(0, true, a), "reset clears confirmation history");
            check(reader.observe(0, true, a).has_value(), "reset tile confirms again after two frames");
            sudoku::TileReader single(1);
            check(single.observe(0, true, a).has_value(), "confirmationFrames=1 confirms immediately");
            // 四块确认后应能拼出 6×6 并求解；缺一块时不能给半张题面。
            {
                sudoku::TileReader board(1);
                const sudoku::Grid3 t0 = {1,2,3,4,5,6,2,3,4};
                const sudoku::Grid3 t1 = {4,5,6,1,2,3,5,6,1};
                const sudoku::Grid3 t2 = {5,6,1,3,4,5,6,1,2};
                sudoku::Grid3 t3 = {2,3,4,6,1,2,3,4,0}; // 故意留一格空白
                sudoku::Grid6 partial{};
                check(!board.confirmedBoard(partial), "incomplete tiles do not produce a board");
                check(board.observe(0, true, t0).has_value() && board.observe(1, true, t1).has_value() &&
                      board.observe(2, true, t2).has_value(),
                      "first three tiles confirm");
                check(!board.confirmedBoard(partial), "three confirmed tiles still yield no board");
                check(!board.observe(3, false, t3), "an unusable fourth tile stays unconfirmed");
                check(board.observe(3, true, t3).has_value(), "fourth tile confirms after a fresh usable frame");
                sudoku::Grid6 full{};
                check(board.confirmedBoard(full), "four confirmed tiles produce the 6x6 board");
                check(full[0] == 1 && full[5] == 6 && full[6] == 4 && full[35] == 0,
                      "board places tiles by index and keeps the blank cell");
                auto answer = full;
                check(sudoku::solve(answer) && answer[35] == 5,
                      "solver fills the blank from the confirmed board");
            }
            // 预检测 Tag 与逐块检测必须等价，保证一帧只做一次 ArUco 的性能优化不改变结果。
            const auto markersDirect = sudoku::detectTags(tagScene);
            sudoku::TileObservation viaMarkers, viaImage;
            check(sudoku::locateTile(tagScene, markersDirect, 0, viaMarkers) &&
                  sudoku::locateTile(tagScene, 0, viaImage) &&
                  viaMarkers.rectified.size() == viaImage.rectified.size() &&
                  viaMarkers.corners == viaImage.corners,
                  "pre-detected marker path matches per-tile detection");
        }
        // 实体立体卡纸/泡沫板数独回归：灰白底(150) + 拼缝阴影(95..125) + 真黑印刷字(20)，无黑格线。
        // 覆盖：1) 空白格拼缝绝不误识为 1；2) 整块仅 1 个细数字 "1" 不被动态范围吞掉；
        //       3) 全空行（如 T0 底行全空）绝不触发旧版墨迹外接框缩格错位。
        {
            auto makeFoamTile = [](const sudoku::Grid3& cells) {
                cv::Mat img(300, 300, CV_8UC3, cv::Scalar(150, 150, 150));
                for (int r = 0; r < 3; ++r) {
                    for (int c = 0; c < 3; ++c) {
                        const int x0 = c * 100, y0 = r * 100;
                        cv::rectangle(img, cv::Rect(x0 + 2, y0 + 2, 96, 96), cv::Scalar(118, 118, 118), 2);
                        cv::line(img, {x0 + 13, y0 + 14}, {x0 + 13, y0 + 86}, cv::Scalar(106, 106, 106), 3);
                        cv::line(img, {x0 + 14, y0 + 86}, {x0 + 86, y0 + 86}, cv::Scalar(102, 102, 102), 3);
                        if (cells[r * 3 + c]) {
                            const std::string text(1, static_cast<char>('0' + cells[r * 3 + c]));
                            int baseline = 0;
                            const auto sz = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 1.5, 4, &baseline);
                            cv::putText(img, text, {x0 + (100 - sz.width) / 2, y0 + (100 + sz.height) / 2},
                                        cv::FONT_HERSHEY_SIMPLEX, 1.5, cv::Scalar(20, 20, 20), 4, cv::LINE_AA);
                        }
                    }
                }
                return img;
            };
            const std::vector<std::pair<const char*, sudoku::Grid3>> cases = {
                {"foamboard T2-like [.,6,4 / 3,.,2 / .,4,.] rejects seam shadows", {0,6,4, 3,0,2, 0,4,0}},
                {"foamboard T1-like [.,5,. / 1,.,3 / 5,.,4] rejects seam shadows", {0,5,0, 1,0,3, 5,0,4}},
                {"foamboard sparse single digit [1] keeps true ink without blanking", {0,0,0, 0,1,0, 0,0,0}},
                {"foamboard all-blank rejects every shadow seam cleanly", {0,0,0, 0,0,0, 0,0,0}},
                {"foamboard empty bottom row [1,.,3 / 2,5,4 / .,.,.] never shrinks grid", {1,0,3, 2,5,4, 0,0,0}},
            };
            for (const auto& kv : cases) {
                sudoku::TileObservation t;
                t.tileIndex = 0;
                t.localized = true;
                t.rectified = makeFoamTile(kv.second);
                const bool ok = sudoku::recognizeGrid(t);
                if (!ok || t.cells != kv.second) {
                    std::cerr << "FAIL case: " << kv.first << " got:";
                    for (auto v : t.cells) std::cerr << ' ' << int(v);
                    std::cerr << '\n';
                }
                check(ok && t.cells == kv.second, kv.first);
            }
            // 纵向 5px 运动模糊 + 贴 Tag 向下偏移 7px 回归：验证 4/6 不被振铃斩断，靠边 3 不被裁切。
            {
                cv::Mat sharp = makeFoamTile({0,6,4, 3,0,2, 0,4,0});
                cv::Mat blurK = cv::Mat::zeros(5, 1, CV_32F);
                blurK.setTo(1.0f / 5.0f);
                cv::Mat blurred;
                cv::filter2D(sharp, blurred, -1, blurK);
                sudoku::TileObservation t;
                t.tileIndex = 2;
                t.localized = true;
                t.rectified = blurred;
                const sudoku::Grid3 exp = {0,6,4, 3,0,2, 0,4,0};
                check(sudoku::recognizeGrid(t) && t.cells == exp,
                      "blurred foamboard T2 [.,6,4 / 3,.,2 / .,4,.] preserves unbroken 4 and 6");
            }
        }
        // 6×6 2×3 宫格唯一性校验回归：拦截宫内重复，同时放行跨宫合法重复（如 T1 双 5 / T2 双 4 / T3 双 3）。
        {
            check(sudoku::validTileRowsCols({0,5,0, 1,0,3, 5,0,4}, 1), "T1 cross-box repeat of 5 is legal");
            check(sudoku::validTileRowsCols({0,6,4, 3,0,2, 0,4,0}, 2), "T2 cross-box repeat of 4 is legal");
            check(sudoku::validTileRowsCols({0,3,0, 0,4,5, 3,0,2}, 3), "T3 cross-box repeat of 3 is legal");
            check(!sudoku::validTileRowsCols({2,0,0, 0,0,2, 0,0,0}, 0), "T0 duplicate inside upper 2x3 box is rejected");
            check(!sudoku::validTileRowsCols({0,0,0, 4,0,0, 0,4,0}, 2), "T2 duplicate inside lower 2x3 box is rejected");
            check(!sudoku::validTileRowsCols({0,0,0, 0,3,0, 3,0,0}, 3), "T3 duplicate inside lower 2x3 box is rejected");
        }
        // 近距自愈升级回归：远距小 Tag(<22px)需 4 帧才首次锁存，且驶近后高置信大图可自动覆写升级旧锁存，反向不降级。
        {
            sudoku::TileReader up(2);
            const sudoku::Grid3 farWrong = {0,2,0, 3,0,2, 0,4,0};
            const sudoku::Grid3 nearTrue = {0,6,4, 3,0,2, 0,4,0};
            check(!up.observe(2, true, farWrong, 18.f, 0.80), "far tag (18px) frame 1 does not latch");
            check(!up.observe(2, true, farWrong, 18.f, 0.80), "far tag (18px) frame 2 does not latch yet");
            check(!up.observe(2, true, farWrong, 18.f, 0.80), "far tag (18px) frame 3 does not latch yet");
            const auto first = up.observe(2, true, farWrong, 18.f, 0.80);
            check(first.has_value() && first->cells == farWrong, "far tag (18px) latches on 4th consistent frame");
            check(!up.observe(2, true, nearTrue, 46.f, 0.99), "close-up upgrade needs 2 consistent frames");
            const auto upgraded = up.observe(2, true, nearTrue, 46.f, 0.99);
            check(upgraded.has_value() && upgraded->cells == nearTrue && up.latchedCells(2) == nearTrue,
                  "close-up sharp read (46px) upgrades latched tile and emits updated ConfirmedTile");
            // 已经近距清晰锁存后，远距低质帧绝不能覆盖降级
            for (int k = 0; k < 5; ++k) {
                check(!up.observe(2, true, farWrong, 20.f, 0.99), "far tag never downgrades sharper close-up latch");
            }
            check(up.latchedCells(2) == nearTrue, "latched cells stay upgraded after distant noisy frames");
        }
        // 严格先后顺序确认回归（strictExpectedTile）：当目标仍为 Tile 0 时，即使画面里看到完整的 Tile 1 (Tag 2+3)，
        // 也必须上报 lastIds=[2,3] 供 F407 立即倒车，同时严禁提前锁存 Tile 1；待目标推进到 1 后才正常确认 Tile 1！
        {
            cv::Mat scene(640, 640, CV_8UC3, cv::Scalar(220, 220, 220));
            cv::Mat m2, m3;
            drawTag(2, 80, m2);
            drawTag(3, 80, m3);
            cv::cvtColor(m2, m2, cv::COLOR_GRAY2BGR);
            cv::cvtColor(m3, m3, cv::COLOR_GRAY2BGR);
            m2.copyTo(scene(cv::Rect(60, 60, 80, 80)));
            m3.copyTo(scene(cv::Rect(500, 500, 80, 80)));
            const sudoku::Grid3 gt1 = {0,5,0, 1,0,3, 5,0,4};
            const int g0 = 150, step = 110;
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) {
                const int x0 = g0 + c * step, y0 = g0 + r * step;
                // 刻意画深灰 L 形卡纸拼缝，同步验证 L 形拼缝剔除！
                cv::line(scene, {x0 + 4, y0 + 4}, {x0 + 4, y0 + step - 4}, cv::Scalar(65, 65, 65), 2);
                cv::line(scene, {x0 + 4, y0 + step - 4}, {x0 + step - 4, y0 + step - 4}, cv::Scalar(65, 65, 65), 2);
                if (gt1[r * 3 + c]) {
                    const std::string text(1, static_cast<char>('0' + gt1[r * 3 + c]));
                    int bl = 0;
                    const auto sz = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 1.5, 4, &bl);
                    cv::putText(scene, text, {x0 + (step - sz.width) / 2, y0 + (step + sz.height) / 2},
                                cv::FONT_HERSHEY_SIMPLEX, 1.5, cv::Scalar(15, 15, 15), 4, cv::LINE_AA);
                }
            }
            sudoku::TileReader ordered(2);
            sudoku::TileReader nearReader(2);
            for (int i = 0; i < 4; ++i)
                check(nearReader.readAll(scene, {}, true, -1, false, 1).empty() &&
                      nearReader.tagZone().visible && !nearReader.tileLatched(1),
                      "moving pass finds tags without voting");
            for (int i = 0; i < 3; ++i)
                check(nearReader.readAll(scene, {}, true, -1, true, 2).empty() &&
                      !nearReader.tileLatched(1), "far board not eligible");
            check(nearReader.readAll(scene, {}, true, -1, true, 1).empty() &&
                  nearReader.readAll(scene, {}, true, -1, false, 1).empty() &&
                  nearReader.readAll(scene, {}, true, -1, true, 1).empty() &&
                  nearReader.readAll(scene, {}, true, -1, true, 1).size() == 1 &&
                  nearReader.latchedCells(1) == gt1, "stationary votes restart after motion");
            const auto b0 = ordered.readAll(scene, sudoku::Config{}, true, 0);
            const auto b1 = ordered.readAll(scene, sudoku::Config{}, true, 0);
            const bool sawTag2 = std::find(ordered.lastIds().begin(), ordered.lastIds().end(), 2) != ordered.lastIds().end();
            const bool sawTag3 = std::find(ordered.lastIds().begin(), ordered.lastIds().end(), 3) != ordered.lastIds().end();
            check(sawTag2 && sawTag3 && b0.empty() && b1.empty() && !ordered.tileLatched(1),
                  "strictExpectedTile=0 reports future tags 2/3 for reverse trigger without prematurely latching tile 1");
            const auto c0 = ordered.readAll(scene, sudoku::Config{}, true, 1);
            const auto c1 = ordered.readAll(scene, sudoku::Config{}, true, 1);
            check(c0.empty() && c1.size() == 1 && c1[0].index == 1 && c1[0].cells == gt1,
                  "strictExpectedTile=1 cleanly confirms tile 1 with L-seam rejection after tile 0 completes");
        }
        // solveUnique 回归：唯一解必须写回答案；多解（漏读一格）、冲突或越界格值必须返回 false 且不污染输入。
        {
            const sudoku::Grid6 uniquePuzzle = {
                1,2,3, 4,5,6,
                4,5,6, 1,2,3,
                2,3,4, 5,6,1,
                5,6,1, 2,3,4,
                3,4,5, 6,1,2,
                6,1,2, 3,4,0
            };
            auto ans = uniquePuzzle;
            check(sudoku::solveUnique(ans) && ans[35] == 5,
                  "solveUnique solves a unique 6x6 board and writes the solution");

            // 清空前两行（2×3 宫内可互换两行）制造多解：solve() 能找出一解，但 solveUnique() 必须拒绝并保持输入不变。
            const sudoku::Grid6 ambiguousPuzzle = {
                0,0,0, 0,0,0,
                0,0,0, 0,0,0,
                2,3,4, 5,6,1,
                5,6,1, 2,3,4,
                3,4,5, 6,1,2,
                6,1,2, 3,4,5
            };
            auto amb = ambiguousPuzzle;
            check(!sudoku::solveUnique(amb) && amb == ambiguousPuzzle,
                  "solveUnique rejects ambiguous board without mutating input");
            auto any = ambiguousPuzzle;
            check(sudoku::solve(any), "solve still finds one solution on ambiguous board");

            // 行内重复冲突必须拒绝。
            auto conflict = uniquePuzzle;
            conflict[35] = 6;
            const auto conflictOrig = conflict;
            check(!sudoku::solveUnique(conflict) && conflict == conflictOrig,
                  "solveUnique rejects conflicting initial digits");

            // 越界数字 7 必须拒绝。
            auto dirty = uniquePuzzle;
            dirty[0] = 7;
            const auto dirtyOrig = dirty;
            check(!sudoku::solveUnique(dirty) && dirty == dirtyOrig,
                  "solveUnique rejects out-of-range digit (>6)");
        }
        // 贴歪数字（±18° 旋转）与低对比度/细笔画数字识别回归测试。
        {
            const sudoku::Grid3 want = {1,2,3, 4,5,6, 0,1,0};
            cv::Mat tiltedTile(300, 300, CV_8UC3, cv::Scalar(225, 225, 225));
            const double angles[9] = {18.0, -18.0, 20.0, -20.0, 16.0, -16.0, 0.0, -22.0, 0.0};
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    const int idx = r * 3 + c;
                    if (!want[idx]) continue;
                    cv::Mat cell(100, 100, CV_8UC3, cv::Scalar(225, 225, 225));
                    const std::string text(1, static_cast<char>('0' + want[idx]));
                    int baseline = 0;
                    const auto sz = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 1.35, 2, &baseline);
                    // 模拟轻反光/低对比度墨迹（灰度 145 对 225 背景）
                    const cv::Scalar inkColor = (idx == 7) ? cv::Scalar(145, 145, 145) : cv::Scalar(55, 55, 55);
                    cv::putText(cell, text, {(100 - sz.width) / 2, (100 + sz.height) / 2},
                                cv::FONT_HERSHEY_SIMPLEX, 1.35, inkColor, 2, cv::LINE_AA);
                    const cv::Mat rot = cv::getRotationMatrix2D(cv::Point2f(50.f, 50.f), angles[idx], 1.0);
                    cv::Mat warped;
                    cv::warpAffine(cell, warped, rot, cell.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
                    warped.copyTo(tiltedTile(cv::Rect(c * 100, r * 100, 100, 100)));
                }
            }
            sudoku::TileObservation tiltedObs;
            tiltedObs.tileIndex = 0;
            tiltedObs.rectified = tiltedTile;
            tiltedObs.localized = true;
            const bool ok = sudoku::recognizeGrid(tiltedObs);
            if (!ok || tiltedObs.cells != want) {
                std::cerr << "tilted got:";
                for (auto v : tiltedObs.cells) std::cerr << ' ' << int(v);
                std::cerr << " rec:";
                for (auto b : tiltedObs.recognized) std::cerr << ' ' << int(b);
                std::cerr << '\n';
            }
            check(ok && tiltedObs.cells == want,
                  "multi-angle deskew recognizes +-16..22 deg tilted and low-contrast digits 1..6");
        }
        std::cout << "All Sudoku tests passed. AprilTag and real-font OCR still need fixture/field calibration.\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
