#include "app.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace {

// ---- layout (logical units; the window scales this to any size) -----------
constexpr float kWindowW = 1280.f;
constexpr float kWindowH = 720.f;
constexpr int kRows = 29;
constexpr int kCols = 45;
constexpr float kCell = 20.f;
constexpr float kGridX = 24.f;
constexpr float kGridY = 72.f;
constexpr float kPanelX = 940.f;
constexpr float kPanelW = 316.f;

// ---- behaviour -------------------------------------------------------------
constexpr float kRobotStepSeconds = 0.07f;  // per unit of terrain cost
constexpr const char* kMapFile = "saved_map.txt";
constexpr std::array<float, 6> kSpeeds = {15.f, 40.f, 100.f, 250.f, 600.f, 2000.f};

// ---- palette ---------------------------------------------------------------
const sf::Color kBackground(18, 20, 28);
const sf::Color kPanelBg(27, 31, 43);
const sf::Color kEmpty(42, 48, 64);
const sf::Color kWall(118, 128, 154);
const sf::Color kMud(122, 88, 56);
const sf::Color kStartColor(60, 200, 120);
const sf::Color kGoalColor(235, 80, 90);
const sf::Color kPathColor(255, 196, 64);
const sf::Color kHeatLow(40, 70, 150);
const sf::Color kHeatHigh(90, 205, 230);
const sf::Color kRobotColor(245, 250, 255);
const sf::Color kTextColor(226, 230, 240);
const sf::Color kDim(128, 136, 156);
const sf::Color kAccent(110, 170, 255);
const sf::Color kGood(100, 220, 140);
const sf::Color kBad(240, 110, 110);

const char* const kFontCandidates[] = {
    "assets/font.ttf",
    "assets/arial.ttf",
    "C:/Windows/Fonts/segoeui.ttf",
    "C:/Windows/Fonts/arial.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    "/System/Library/Fonts/Supplemental/Arial.ttf",
    "/Library/Fonts/Arial.ttf",
};

sf::Font loadFontOrThrow() {
    sf::Font font;
    for (const char* path : kFontCandidates) {
        if (std::filesystem::exists(path) && font.openFromFile(path)) return font;
    }
    throw std::runtime_error(
        "No usable font found. Put a .ttf file at assets/font.ttf "
        "(for example DejaVu Sans or Roboto).");
}

sf::Color lerpColor(sf::Color a, sf::Color b, float t) {
    auto mix = [t](std::uint8_t x, std::uint8_t y) {
        return static_cast<std::uint8_t>(static_cast<float>(x) +
                                         (static_cast<float>(y) - static_cast<float>(x)) * t);
    };
    return sf::Color(mix(a.r, b.r), mix(a.g, b.g), mix(a.b, b.b));
}

std::string fixed(double value, int precision) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(precision) << value;
    return os.str();
}

// Cells on the straight line from a (exclusive) to b (inclusive), so fast
// mouse movement does not leave gaps when painting.
std::vector<rpp::Position> lineCells(rpp::Position a, rpp::Position b) {
    std::vector<rpp::Position> cells;
    const int dr = b.row - a.row;
    const int dc = b.col - a.col;
    const int steps = std::max(std::abs(dr), std::abs(dc));
    if (steps == 0) {
        cells.push_back(b);
        return cells;
    }
    for (int i = 1; i <= steps; ++i) {
        cells.push_back(rpp::Position{
            a.row + static_cast<int>(std::lround(static_cast<double>(dr) * i / steps)),
            a.col + static_cast<int>(std::lround(static_cast<double>(dc) * i / steps))});
    }
    return cells;
}

}  // namespace

// ---------------------------------------------------------------------------
// construction / main loop
// ---------------------------------------------------------------------------

App::App()
    : window_(sf::VideoMode({static_cast<unsigned>(kWindowW), static_cast<unsigned>(kWindowH)}),
              "Autonomous Robot Path Planner"),
      font_(loadFontOrThrow()),
      text_(font_),
      grid_(kRows, kCols),
      start_{1, 1},
      goal_{rpp::lastOddIndex(kRows), rpp::lastOddIndex(kCols)},
      robotPos_(start_),
      rng_(std::random_device{}()) {
    window_.setFramerateLimit(60);
    updateView();

    robotShape_.setRadius(kCell * 0.32f);
    robotShape_.setOrigin({kCell * 0.32f, kCell * 0.32f});
    robotShape_.setFillColor(kRobotColor);
    robotShape_.setOutlineColor(kBackground);
    robotShape_.setOutlineThickness(2.f);

    randomTerrain();
    setStatus("Press 1-4 to pick an algorithm, Space to run");
}

void App::run() {
    sf::Clock clock;
    while (window_.isOpen()) {
        while (const std::optional<sf::Event> event = window_.pollEvent()) handleEvent(*event);
        update(clock.restart().asSeconds());
        render();
    }
}

void App::updateView() {
    // Keep a fixed logical size and letterbox when the window is resized.
    const sf::Vector2u size = window_.getSize();
    const float windowRatio = static_cast<float>(size.x) / static_cast<float>(std::max(1u, size.y));
    const float viewRatio = kWindowW / kWindowH;

    float sizeX = 1.f, sizeY = 1.f, posX = 0.f, posY = 0.f;
    if (windowRatio >= viewRatio) {
        sizeX = viewRatio / windowRatio;
        posX = (1.f - sizeX) / 2.f;
    } else {
        sizeY = windowRatio / viewRatio;
        posY = (1.f - sizeY) / 2.f;
    }

    sf::View view(sf::FloatRect({0.f, 0.f}, {kWindowW, kWindowH}));
    view.setViewport(sf::FloatRect({posX, posY}, {sizeX, sizeY}));
    window_.setView(view);
}

// ---------------------------------------------------------------------------
// input
// ---------------------------------------------------------------------------

void App::handleEvent(const sf::Event& event) {
    if (event.is<sf::Event::Closed>()) {
        window_.close();
    } else if (event.is<sf::Event::Resized>()) {
        updateView();
    } else if (const auto* key = event.getIf<sf::Event::KeyPressed>()) {
        handleKey(key->code);
    } else if (const auto* press = event.getIf<sf::Event::MouseButtonPressed>()) {
        handleMousePress(*press);
    } else if (const auto* move = event.getIf<sf::Event::MouseMoved>()) {
        handleMouseMove(move->position);
    } else if (event.is<sf::Event::MouseButtonReleased>()) {
        drag_ = Drag::None;
        lastCell_.reset();
    }
}

void App::handleKey(sf::Keyboard::Key key) {
    using K = sf::Keyboard::Key;

    switch (key) {
        case K::Escape: window_.close(); break;

        case K::Num1: setAlgorithm(rpp::Algorithm::BFS); break;
        case K::Num2: setAlgorithm(rpp::Algorithm::Dijkstra); break;
        case K::Num3: setAlgorithm(rpp::Algorithm::AStar); break;
        case K::Num4: setAlgorithm(rpp::Algorithm::Greedy); break;

        case K::Space: runSearch(true); break;
        case K::Enter: startRobot(); break;
        case K::B: runBenchmark(); break;

        case K::H: {
            const int next = (static_cast<int>(options_.heuristic) + 1) % 4;
            options_.heuristic = static_cast<rpp::Heuristic>(next);
            setStatus(std::string("Heuristic: ") + rpp::heuristicName(options_.heuristic));
            onInputsChanged();
            break;
        }
        case K::D:
            options_.allowDiagonal = !options_.allowDiagonal;
            // Manhattan overestimates diagonal moves, so pair each movement mode
            // with the heuristic that stays admissible for it.
            if (options_.allowDiagonal && options_.heuristic == rpp::Heuristic::Manhattan)
                options_.heuristic = rpp::Heuristic::Octile;
            else if (!options_.allowDiagonal && options_.heuristic == rpp::Heuristic::Octile)
                options_.heuristic = rpp::Heuristic::Manhattan;
            setStatus(std::string(options_.allowDiagonal ? "Diagonal movement ON" : "Diagonal movement OFF") +
                      "  (heuristic: " + rpp::heuristicName(options_.heuristic) + ")");
            onInputsChanged();
            break;
        case K::Tab:
            brush_ = static_cast<Brush>((static_cast<int>(brush_) + 1) % 3);
            break;

        case K::M: newMaze(); break;
        case K::T: randomTerrain(); break;
        case K::C: clearMap(); break;
        case K::R: resetAll(); break;

        case K::Up: changeSpeed(+1); break;
        case K::Down: changeSpeed(-1); break;

        case K::F5: saveToFile(); break;
        case K::F9: loadFromFile(); break;

        default: break;
    }
}

void App::handleMousePress(const sf::Event::MouseButtonPressed& press) {
    const auto cell = cellAt(press.position);
    if (!cell) return;

    if (press.button == sf::Mouse::Button::Left) {
        if (*cell == start_)
            drag_ = Drag::Start;
        else if (*cell == goal_)
            drag_ = Drag::Goal;
        else
            drag_ = Drag::Paint;
    } else if (press.button == sf::Mouse::Button::Right) {
        drag_ = Drag::Erase;
    } else {
        return;
    }

    lastCell_ = *cell;
    if (applyAt(*cell)) onInputsChanged();
}

void App::handleMouseMove(sf::Vector2i pixel) {
    if (drag_ == Drag::None) return;

    const auto cell = cellAt(pixel);
    if (!cell || (lastCell_ && *lastCell_ == *cell)) return;

    bool changed = false;
    if (lastCell_ && (drag_ == Drag::Paint || drag_ == Drag::Erase)) {
        for (const rpp::Position& p : lineCells(*lastCell_, *cell)) changed |= applyAt(p);
    } else {
        changed = applyAt(*cell);
    }

    lastCell_ = *cell;
    if (changed) onInputsChanged();
}

bool App::applyAt(rpp::Position cell) {
    switch (drag_) {
        case Drag::Start:
            if (cell != start_ && cell != goal_ && grid_.isWalkable(cell.row, cell.col)) {
                start_ = cell;
                return true;
            }
            return false;
        case Drag::Goal:
            if (cell != goal_ && cell != start_ && grid_.isWalkable(cell.row, cell.col)) {
                goal_ = cell;
                return true;
            }
            return false;
        case Drag::Paint: return paintCell(cell, brushTerrain());
        case Drag::Erase: return paintCell(cell, rpp::Terrain::Empty);
        case Drag::None: break;
    }
    return false;
}

bool App::paintCell(rpp::Position cell, rpp::Terrain terrain) {
    if (!grid_.inBounds(cell.row, cell.col) || cell == start_ || cell == goal_) return false;
    if (grid_.at(cell.row, cell.col) == terrain) return false;
    grid_.set(cell.row, cell.col, terrain);
    return true;
}

std::optional<rpp::Position> App::cellAt(sf::Vector2i pixel) const {
    const sf::Vector2f p = window_.mapPixelToCoords(pixel);
    const int col = static_cast<int>(std::floor((p.x - kGridX) / kCell));
    const int row = static_cast<int>(std::floor((p.y - kGridY) / kCell));
    if (!grid_.inBounds(row, col)) return std::nullopt;
    return rpp::Position{row, col};
}

rpp::Terrain App::brushTerrain() const {
    switch (brush_) {
        case Brush::Wall: return rpp::Terrain::Wall;
        case Brush::Mud: return rpp::Terrain::Mud;
        case Brush::Erase: return rpp::Terrain::Empty;
    }
    return rpp::Terrain::Wall;
}

// ---------------------------------------------------------------------------
// actions
// ---------------------------------------------------------------------------

void App::setAlgorithm(rpp::Algorithm algorithm) {
    algorithm_ = algorithm;
    runSearch(true);
}

void App::runSearch(bool animate) {
    const auto finder = rpp::makePathFinder(algorithm_);
    result_ = finder->search(grid_, start_, goal_, options_);
    hasResult_ = true;
    rebuildOrders();

    exploreShown_ = animate ? 0 : result_.visited.size();
    pathShown_ = animate ? 0 : result_.path.size();
    exploreProgress_ = static_cast<float>(exploreShown_);
    pathProgress_ = static_cast<float>(pathShown_);

    robotActive_ = false;
    robotPos_ = start_;

    if (animate) setStatus(result_.found ? "Path found" : "No path exists");
}

void App::rebuildOrders() {
    const std::size_t total = static_cast<std::size_t>(kRows) * kCols;
    visitOrder_.assign(total, -1);
    pathOrder_.assign(total, -1);

    for (std::size_t i = 0; i < result_.visited.size(); ++i) {
        const rpp::Position p = result_.visited[i];
        int& slot = visitOrder_[static_cast<std::size_t>(p.row) * kCols + p.col];
        if (slot < 0) slot = static_cast<int>(i);
    }
    for (std::size_t i = 0; i < result_.path.size(); ++i) {
        const rpp::Position p = result_.path[i];
        pathOrder_[static_cast<std::size_t>(p.row) * kCols + p.col] = static_cast<int>(i);
    }
}

void App::runBenchmark() {
    constexpr int kRuns = 50;
    const rpp::Algorithm all[4] = {rpp::Algorithm::BFS, rpp::Algorithm::Dijkstra,
                                   rpp::Algorithm::AStar, rpp::Algorithm::Greedy};

    for (int i = 0; i < 4; ++i) {
        const auto finder = rpp::makePathFinder(all[i]);
        const rpp::SearchResult first = finder->search(grid_, start_, goal_, options_);

        double totalUs = first.timeUs;
        for (int k = 1; k < kRuns; ++k)
            totalUs += finder->search(grid_, start_, goal_, options_).timeUs;

        bench_[i] = BenchRow{all[i], first.found, first.pathCost, first.nodesExplored(),
                             totalUs / kRuns / 1000.0};
    }
    benchValid_ = true;
    setStatus("Benchmark complete (average of 50 runs)");
}

void App::startRobot() {
    if (!hasResult_ || !result_.found) {
        setStatus("Find a path first (Space)");
        return;
    }
    exploreShown_ = result_.visited.size();
    pathShown_ = result_.path.size();
    robotActive_ = true;
    robotIndex_ = 0;
    robotTimer_ = 0.f;
    robotPos_ = start_;
}

void App::onInputsChanged() {
    benchValid_ = false;
    if (hasResult_)
        runSearch(false);  // live re-planning while editing
    else
        robotPos_ = start_;
}

void App::clearResult() {
    hasResult_ = false;
    result_ = rpp::SearchResult{};
    visitOrder_.clear();
    pathOrder_.clear();
    exploreShown_ = pathShown_ = 0;
    exploreProgress_ = pathProgress_ = 0.f;
    robotActive_ = false;
    robotPos_ = start_;
    benchValid_ = false;
}

void App::newMaze() {
    grid_.generateMaze(rng_());
    start_ = {1, 1};
    goal_ = {rpp::lastOddIndex(kRows), rpp::lastOddIndex(kCols)};
    clearResult();
    setStatus("Maze generated");
}

void App::randomTerrain() {
    grid_.scatterRandom(0.22, 0.14, rng_(), {start_, goal_});
    clearResult();
    setStatus("Random terrain generated");
}

void App::clearMap() {
    grid_.clear();
    clearResult();
    setStatus("Map cleared");
}

void App::resetAll() {
    grid_.clear();
    start_ = {1, 1};
    goal_ = {rpp::lastOddIndex(kRows), rpp::lastOddIndex(kCols)};
    clearResult();
    setStatus("Reset");
}

void App::saveToFile() {
    setStatus(rpp::saveMap(kMapFile, grid_, start_, goal_) ? std::string("Saved to ") + kMapFile
                                                           : "Could not save map");
}

void App::loadFromFile() {
    auto data = rpp::loadMap(kMapFile);
    if (!data || data->grid.rows() != kRows || data->grid.cols() != kCols) {
        setStatus(std::string("Could not load ") + kMapFile);
        return;
    }
    grid_ = std::move(data->grid);
    start_ = data->start;
    goal_ = data->goal;
    clearResult();
    setStatus(std::string("Loaded ") + kMapFile);
}

void App::changeSpeed(int delta) {
    const int next = static_cast<int>(speedIndex_) + delta;
    speedIndex_ = static_cast<std::size_t>(std::clamp(next, 0, static_cast<int>(kSpeeds.size()) - 1));
}

void App::setStatus(const std::string& message) {
    status_ = message;
    statusTimer_ = 4.f;
}

// ---------------------------------------------------------------------------
// per-frame update
// ---------------------------------------------------------------------------

void App::update(float dt) {
    if (statusTimer_ > 0.f) statusTimer_ -= dt;

    if (hasResult_) {
        if (exploreShown_ < result_.visited.size()) {
            exploreProgress_ += dt * kSpeeds[speedIndex_];
            exploreShown_ = std::min(result_.visited.size(), static_cast<std::size_t>(exploreProgress_));
        } else if (pathShown_ < result_.path.size()) {
            pathProgress_ += dt * kSpeeds[speedIndex_] * 0.5f;
            pathShown_ = std::min(result_.path.size(), static_cast<std::size_t>(pathProgress_));
        }
    }

    if (robotActive_) {
        robotTimer_ += dt;
        while (robotIndex_ + 1 < result_.path.size()) {
            const rpp::Position next = result_.path[robotIndex_ + 1];
            // The robot slows down in mud: time per step scales with terrain cost.
            const float needed = kRobotStepSeconds * static_cast<float>(grid_.cost(next.row, next.col));
            if (robotTimer_ < needed) break;
            robotTimer_ -= needed;
            ++robotIndex_;
            robotPos_ = next;
        }
        if (robotIndex_ + 1 >= result_.path.size()) robotActive_ = false;
    }
}

// ---------------------------------------------------------------------------
// drawing
// ---------------------------------------------------------------------------

void App::render() {
    window_.clear(kBackground);
    drawHeader();
    drawGrid();
    drawPanel();
    drawFooter();
    window_.display();
}

void App::drawText(const std::string& s, float x, float y, unsigned size, sf::Color color, bool bold) {
    text_.setString(s);
    text_.setCharacterSize(size);
    text_.setFillColor(color);
    text_.setStyle(bold ? sf::Text::Bold : sf::Text::Regular);
    text_.setPosition({x, y});
    window_.draw(text_);
}

void App::drawRect(float x, float y, float w, float h, sf::Color color) {
    rect_.setSize({w, h});
    rect_.setPosition({x, y});
    rect_.setFillColor(color);
    window_.draw(rect_);
}

void App::drawHeader() {
    drawText("AUTONOMOUS ROBOT PATH PLANNER", kGridX, 14.f, 24, kTextColor, true);
    drawText("Interactive pathfinding visualizer  |  BFS - Dijkstra - A* - Greedy", kGridX, 46.f, 13, kDim);
    if (statusTimer_ > 0.f) drawText(status_, 600.f, 46.f, 13, kAccent);
}

void App::drawGrid() {
    const float heatDenominator =
        static_cast<float>(std::max<std::size_t>(1, result_.visited.size() > 1 ? result_.visited.size() - 1 : 1));

    for (int r = 0; r < kRows; ++r) {
        for (int c = 0; c < kCols; ++c) {
            const std::size_t idx = static_cast<std::size_t>(r) * kCols + c;

            sf::Color color = kEmpty;
            switch (grid_.at(r, c)) {
                case rpp::Terrain::Wall: color = kWall; break;
                case rpp::Terrain::Mud: color = kMud; break;
                case rpp::Terrain::Empty: break;
            }

            if (hasResult_) {
                const int visited = visitOrder_[idx];
                if (visited >= 0 && static_cast<std::size_t>(visited) < exploreShown_) {
                    const float t = static_cast<float>(visited) / heatDenominator;
                    color = lerpColor(color, lerpColor(kHeatLow, kHeatHigh, t), 0.88f);
                }
                const int onPath = pathOrder_[idx];
                if (onPath >= 0 && static_cast<std::size_t>(onPath) < pathShown_) color = kPathColor;
            }

            if (r == start_.row && c == start_.col) color = kStartColor;
            if (r == goal_.row && c == goal_.col) color = kGoalColor;

            drawRect(kGridX + static_cast<float>(c) * kCell, kGridY + static_cast<float>(r) * kCell,
                     kCell - 2.f, kCell - 2.f, color);
        }
    }

    // Robot: always visible, parked on the start cell until it is sent off.
    robotShape_.setPosition({kGridX + static_cast<float>(robotPos_.col) * kCell + (kCell - 2.f) / 2.f,
                             kGridY + static_cast<float>(robotPos_.row) * kCell + (kCell - 2.f) / 2.f});
    window_.draw(robotShape_);
}

void App::drawPanel() {
    drawRect(kPanelX, kGridY, kPanelW, static_cast<float>(kRows) * kCell, kPanelBg);

    const float x = kPanelX + 16.f;
    float y = kGridY + 12.f;
    const float line = 20.f;

    auto header = [&](const std::string& title) {
        drawText(title, x, y, 13, kAccent, true);
        y += line + 2.f;
    };
    auto row = [&](const std::string& label, const std::string& value, sf::Color color = kTextColor) {
        drawText(label, x, y, 14, kDim);
        drawText(value, x + 100.f, y, 14, color);
        y += line;
    };

    // --- settings ---
    header("SETTINGS");
    const bool usesHeuristic =
        algorithm_ == rpp::Algorithm::AStar || algorithm_ == rpp::Algorithm::Greedy;
    row("Algorithm", rpp::algorithmName(algorithm_));
    const bool inadmissible =
        usesHeuristic && options_.allowDiagonal && options_.heuristic == rpp::Heuristic::Manhattan;
    if (!usesHeuristic)
        row("Heuristic", "-", kDim);
    else if (inadmissible)
        row("Heuristic", std::string(rpp::heuristicName(options_.heuristic)) + " (not optimal)", kBad);
    else
        row("Heuristic", rpp::heuristicName(options_.heuristic));
    row("Movement", options_.allowDiagonal ? "8-way (diagonal)" : "4-way");
    const char* brushName = brush_ == Brush::Wall ? "Wall" : brush_ == Brush::Mud ? "Mud" : "Eraser";
    row("Brush", brushName);
    row("Speed", fixed(kSpeeds[speedIndex_], 0) + " cells/s");
    y += 10.f;

    // --- last run ---
    header("LAST RUN");
    if (hasResult_) {
        row("Status", result_.found ? "Path found" : "No path", result_.found ? kGood : kBad);
        row("Cost", result_.found ? fixed(result_.pathCost, 1) : "-");
        row("Length", result_.found ? std::to_string(result_.path.size() - 1) + " steps" : "-");
        row("Explored", std::to_string(result_.nodesExplored()) + " nodes");
        row("Time", fixed(result_.timeUs / 1000.0, 3) + " ms");
    } else {
        row("Status", "Not run yet", kDim);
        row("Cost", "-", kDim);
        row("Length", "-", kDim);
        row("Explored", "-", kDim);
        row("Time", "-", kDim);
    }
    y += 10.f;

    // --- benchmark ---
    header("BENCHMARK  (press B)");
    if (benchValid_) {
        drawText("Algo", x, y, 12, kDim);
        drawText("Cost", x + 80.f, y, 12, kDim);
        drawText("Nodes", x + 150.f, y, 12, kDim);
        drawText("Time ms", x + 220.f, y, 12, kDim);
        y += line;

        double bestCost = 1e18;
        std::size_t bestNodes = static_cast<std::size_t>(-1);
        for (const BenchRow& b : bench_) {
            if (!b.found) continue;
            bestCost = std::min(bestCost, b.cost);
            bestNodes = std::min(bestNodes, b.nodes);
        }
        for (const BenchRow& b : bench_) {
            drawText(rpp::algorithmName(b.algorithm), x, y, 14, kTextColor);
            if (b.found) {
                drawText(fixed(b.cost, 1), x + 80.f, y, 14,
                         std::fabs(b.cost - bestCost) < 1e-9 ? kGood : kTextColor);
                drawText(std::to_string(b.nodes), x + 150.f, y, 14, b.nodes == bestNodes ? kGood : kTextColor);
                drawText(fixed(b.timeMs, 3), x + 220.f, y, 14, kTextColor);
            } else {
                drawText("no path", x + 80.f, y, 14, kBad);
            }
            y += line;
        }
    } else {
        drawText("Compare all four algorithms on", x, y, 13, kDim);
        drawText("the current map and settings.", x, y + 18.f, 13, kDim);
        y += 4.f * line;
    }
    y += 10.f;

    // --- legend ---
    header("LEGEND");
    struct Entry {
        const char* label;
        sf::Color color;
    };
    const Entry legend[] = {
        {"Start", kStartColor},  {"Goal", kGoalColor},
        {"Wall", kWall},         {"Mud (cost 5)", kMud},
        {"Explored", lerpColor(kHeatLow, kHeatHigh, 0.5f)}, {"Path", kPathColor},
        {"Robot", kRobotColor},
    };
    for (std::size_t i = 0; i < std::size(legend); ++i) {
        const float lx = x + static_cast<float>(i % 2) * 140.f;
        const float ly = y + static_cast<float>(i / 2) * line;
        drawRect(lx, ly + 3.f, 12.f, 12.f, legend[i].color);
        drawText(legend[i].label, lx + 20.f, ly, 13, kTextColor);
    }
}

void App::drawFooter() {
    const float y = kGridY + static_cast<float>(kRows) * kCell + 14.f;
    drawText("1-4 Algorithm   Space Run   Enter Send robot   H Heuristic   D Diagonals   Tab Brush   B Benchmark   Up/Down Speed",
             kGridX, y, 13, kDim);
    drawText("Left-drag Paint / move Start & Goal   Right-drag Erase   M Maze   T Random terrain   C Clear   R Reset   F5 Save   F9 Load",
             kGridX, y + 18.f, 13, kDim);
}
