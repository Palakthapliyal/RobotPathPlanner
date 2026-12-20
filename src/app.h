#pragma once

#include <SFML/Graphics.hpp>

#include <array>
#include <cstddef>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "rpp/algorithms.h"
#include "rpp/grid.h"
#include "rpp/map_io.h"
#include "rpp/pathfinder.h"

// Interactive visualiser. All search logic lives in the rpp core library;
// this class only handles input, animation and drawing.
class App {
public:
    App();
    void run();

private:
    enum class Brush { Wall, Mud, Erase };
    enum class Drag { None, Start, Goal, Paint, Erase };

    struct BenchRow {
        rpp::Algorithm algorithm = rpp::Algorithm::BFS;
        bool found = false;
        double cost = 0.0;
        std::size_t nodes = 0;
        double timeMs = 0.0;
    };

    // events
    void handleEvent(const sf::Event& event);
    void handleKey(sf::Keyboard::Key key);
    void handleMousePress(const sf::Event::MouseButtonPressed& press);
    void handleMouseMove(sf::Vector2i pixel);
    bool applyAt(rpp::Position cell);
    bool paintCell(rpp::Position cell, rpp::Terrain terrain);
    std::optional<rpp::Position> cellAt(sf::Vector2i pixel) const;

    // actions
    void setAlgorithm(rpp::Algorithm algorithm);
    void runSearch(bool animate);
    void runBenchmark();
    void startRobot();
    void onInputsChanged();
    void clearResult();
    void newMaze();
    void randomTerrain();
    void clearMap();
    void resetAll();
    void saveToFile();
    void loadFromFile();
    void changeSpeed(int delta);
    void setStatus(const std::string& message);
    void rebuildOrders();
    rpp::Terrain brushTerrain() const;

    // frame
    void update(float dt);
    void render();
    void updateView();

    // drawing
    void drawHeader();
    void drawGrid();
    void drawPanel();
    void drawFooter();
    void drawText(const std::string& s, float x, float y, unsigned size, sf::Color color,
                  bool bold = false);
    void drawRect(float x, float y, float w, float h, sf::Color color);

    sf::RenderWindow window_;
    sf::Font font_;
    sf::Text text_;
    sf::RectangleShape rect_;
    sf::CircleShape robotShape_;

    rpp::Grid grid_;
    rpp::Position start_;
    rpp::Position goal_;
    rpp::Algorithm algorithm_ = rpp::Algorithm::AStar;
    rpp::SearchOptions options_;
    Brush brush_ = Brush::Wall;

    // last search + its animation state
    rpp::SearchResult result_;
    bool hasResult_ = false;
    std::vector<int> visitOrder_;  // per cell: index in result_.visited or -1
    std::vector<int> pathOrder_;   // per cell: index in result_.path or -1
    std::size_t exploreShown_ = 0;
    std::size_t pathShown_ = 0;
    float exploreProgress_ = 0.f;
    float pathProgress_ = 0.f;
    std::size_t speedIndex_ = 2;

    // robot
    rpp::Position robotPos_;
    bool robotActive_ = false;
    std::size_t robotIndex_ = 0;
    float robotTimer_ = 0.f;

    // mouse interaction
    Drag drag_ = Drag::None;
    std::optional<rpp::Position> lastCell_;

    // benchmark + status line
    std::array<BenchRow, 4> bench_{};
    bool benchValid_ = false;
    std::string status_;
    float statusTimer_ = 0.f;

    std::mt19937 rng_;
};
