// Dependency-free unit tests for the rpp core library.
// Run with:  ctest --output-on-failure   (or execute rpp_tests directly)

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>

#include "rpp/algorithms.h"
#include "rpp/grid.h"
#include "rpp/map_io.h"
#include "rpp/pathfinder.h"

namespace {

int g_checks = 0;
int g_failures = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        ++g_checks;                                                              \
        if (!(cond)) {                                                           \
            ++g_failures;                                                        \
            std::cerr << __FILE__ << ":" << __LINE__ << "  CHECK failed: " #cond \
                      << "\n";                                                   \
        }                                                                        \
    } while (0)

bool near(double a, double b) { return std::fabs(a - b) < 1e-6; }

rpp::SearchResult run(rpp::Algorithm algo, const rpp::Grid& grid, rpp::Position s,
                      rpp::Position g, const rpp::SearchOptions& opt = {}) {
    return rpp::makePathFinder(algo)->search(grid, s, g, opt);
}

// A path is valid if it starts/ends correctly, only touches walkable cells and
// every hop is a legal single move.
bool validPath(const rpp::Grid& grid, const rpp::SearchResult& r, rpp::Position s,
               rpp::Position g, bool diagonal) {
    if (!r.found || r.path.empty()) return false;
    if (r.path.front() != s || r.path.back() != g) return false;
    for (std::size_t i = 0; i < r.path.size(); ++i) {
        if (!grid.isWalkable(r.path[i].row, r.path[i].col)) return false;
        if (i == 0) continue;
        const int dr = std::abs(r.path[i].row - r.path[i - 1].row);
        const int dc = std::abs(r.path[i].col - r.path[i - 1].col);
        if (dr > 1 || dc > 1 || (dr == 0 && dc == 0)) return false;
        if (dr == 1 && dc == 1 && !diagonal) return false;
    }
    return true;
}

void testBfsOpenGrid() {
    rpp::Grid grid(5, 5);
    auto r = run(rpp::Algorithm::BFS, grid, {0, 0}, {4, 4});
    CHECK(r.found);
    CHECK(r.path.size() == 9);
    CHECK(near(r.pathCost, 8.0));
    CHECK(r.nodesExplored() > 0);
}

void testDiagonalMovement() {
    rpp::Grid grid(5, 5);
    rpp::SearchOptions opt;
    opt.allowDiagonal = true;
    opt.heuristic = rpp::Heuristic::Octile;
    auto r = run(rpp::Algorithm::AStar, grid, {0, 0}, {4, 4}, opt);
    CHECK(r.found);
    CHECK(r.path.size() == 5);
    CHECK(near(r.pathCost, 4 * 1.4));
}

void testNoPath() {
    rpp::Grid grid(5, 5);
    for (int r = 0; r < 5; ++r) grid.set(r, 2, rpp::Terrain::Wall);
    for (auto algo : {rpp::Algorithm::BFS, rpp::Algorithm::Dijkstra, rpp::Algorithm::AStar,
                      rpp::Algorithm::Greedy}) {
        auto r = run(algo, grid, {0, 0}, {4, 4});
        CHECK(!r.found);
        CHECK(r.path.empty());
    }
}

void testBlockedEndpoints() {
    rpp::Grid grid(3, 3);
    grid.set(2, 2, rpp::Terrain::Wall);
    CHECK(!run(rpp::Algorithm::Dijkstra, grid, {0, 0}, {2, 2}).found);
    CHECK(!run(rpp::Algorithm::Dijkstra, grid, {-1, 0}, {1, 1}).found);
}

void testNoCornerCutting() {
    rpp::Grid grid(2, 2);
    grid.set(0, 1, rpp::Terrain::Wall);
    grid.set(1, 0, rpp::Terrain::Wall);
    rpp::SearchOptions opt;
    opt.allowDiagonal = true;
    CHECK(!run(rpp::Algorithm::Dijkstra, grid, {0, 0}, {1, 1}, opt).found);
}

void testMudAvoidance() {
    // Straight line through mud costs 16; the detour along row 0 costs 6.
    rpp::Grid grid(3, 5);
    for (int c = 1; c <= 3; ++c) grid.set(1, c, rpp::Terrain::Mud);

    auto bfs = run(rpp::Algorithm::BFS, grid, {1, 0}, {1, 4});
    auto dij = run(rpp::Algorithm::Dijkstra, grid, {1, 0}, {1, 4});
    auto ast = run(rpp::Algorithm::AStar, grid, {1, 0}, {1, 4});

    CHECK(bfs.found && dij.found && ast.found);
    CHECK(near(bfs.pathCost, 16.0));  // BFS is cost-blind: shortest in steps only
    CHECK(near(dij.pathCost, 6.0));
    CHECK(near(ast.pathCost, 6.0));
}

void testAlgorithmsAgreeOnRandomMaps() {
    const rpp::Position s{0, 0};
    const rpp::Position g{14, 19};

    for (unsigned seed = 0; seed < 150; ++seed) {
        rpp::Grid grid(15, 20);
        grid.scatterRandom(0.25, 0.20, seed, {s, g});

        for (bool diagonal : {false, true}) {
            rpp::SearchOptions opt;
            opt.allowDiagonal = diagonal;
            opt.heuristic = diagonal ? rpp::Heuristic::Octile : rpp::Heuristic::Manhattan;

            auto bfs = run(rpp::Algorithm::BFS, grid, s, g, opt);
            auto dij = run(rpp::Algorithm::Dijkstra, grid, s, g, opt);
            auto ast = run(rpp::Algorithm::AStar, grid, s, g, opt);
            auto gre = run(rpp::Algorithm::Greedy, grid, s, g, opt);

            // Reachability must agree everywhere.
            CHECK(bfs.found == dij.found);
            CHECK(dij.found == ast.found);
            CHECK(ast.found == gre.found);
            if (!dij.found) continue;

            CHECK(validPath(grid, bfs, s, g, diagonal));
            CHECK(validPath(grid, dij, s, g, diagonal));
            CHECK(validPath(grid, ast, s, g, diagonal));
            CHECK(validPath(grid, gre, s, g, diagonal));

            // A* with an admissible heuristic must match Dijkstra's optimum.
            CHECK(near(dij.pathCost, ast.pathCost));
            // Nothing can beat the optimum.
            CHECK(bfs.pathCost >= dij.pathCost - 1e-6);
            CHECK(gre.pathCost >= dij.pathCost - 1e-6);
            // A* never needs more expansions than Dijkstra on a consistent heuristic.
            CHECK(ast.nodesExplored() <= dij.nodesExplored());
        }
    }
}

void testEveryHeuristicIsAdmissibleWithoutDiagonals() {
    rpp::Grid grid(12, 12);
    grid.scatterRandom(0.2, 0.2, 42, {{0, 0}, {11, 11}});
    auto optimum = run(rpp::Algorithm::Dijkstra, grid, {0, 0}, {11, 11});

    for (auto h : {rpp::Heuristic::Manhattan, rpp::Heuristic::Euclidean,
                   rpp::Heuristic::Chebyshev, rpp::Heuristic::Octile}) {
        rpp::SearchOptions opt;
        opt.heuristic = h;
        auto r = run(rpp::Algorithm::AStar, grid, {0, 0}, {11, 11}, opt);
        CHECK(r.found == optimum.found);
        if (r.found) CHECK(near(r.pathCost, optimum.pathCost));
    }
}

void testMazeIsSolvable() {
    for (unsigned seed = 0; seed < 25; ++seed) {
        rpp::Grid grid(29, 45);
        grid.generateMaze(seed);
        const rpp::Position s{1, 1};
        const rpp::Position g{rpp::lastOddIndex(29), rpp::lastOddIndex(45)};
        CHECK(grid.isWalkable(s.row, s.col));
        CHECK(grid.isWalkable(g.row, g.col));
        CHECK(run(rpp::Algorithm::BFS, grid, s, g).found);
    }
}

void testLastOddIndex() {
    CHECK(rpp::lastOddIndex(29) == 27);
    CHECK(rpp::lastOddIndex(45) == 43);
    CHECK(rpp::lastOddIndex(20) == 19);
    CHECK(rpp::lastOddIndex(3) == 1);
}

void testMapRoundTrip() {
    rpp::Grid grid(6, 8);
    grid.set(1, 1, rpp::Terrain::Wall);
    grid.set(2, 3, rpp::Terrain::Mud);
    grid.set(5, 7, rpp::Terrain::Wall);

    const std::string file = "rpp_test_map.tmp";
    CHECK(rpp::saveMap(file, grid, {0, 0}, {4, 6}));

    auto loaded = rpp::loadMap(file);
    CHECK(loaded.has_value());
    if (loaded) {
        CHECK(loaded->grid.rows() == 6 && loaded->grid.cols() == 8);
        CHECK(loaded->start == rpp::Position({0, 0}));
        CHECK(loaded->goal == rpp::Position({4, 6}));
        bool same = true;
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c < 8; ++c) same = same && loaded->grid.at(r, c) == grid.at(r, c);
        CHECK(same);
    }
    std::remove(file.c_str());

    CHECK(!rpp::loadMap("this_file_does_not_exist.txt").has_value());
}

}  // namespace

int main() {
    testBfsOpenGrid();
    testDiagonalMovement();
    testNoPath();
    testBlockedEndpoints();
    testNoCornerCutting();
    testMudAvoidance();
    testAlgorithmsAgreeOnRandomMaps();
    testEveryHeuristicIsAdmissibleWithoutDiagonals();
    testMazeIsSolvable();
    testLastOddIndex();
    testMapRoundTrip();

    std::cout << (g_checks - g_failures) << "/" << g_checks << " checks passed\n";
    return g_failures == 0 ? 0 : 1;
}
