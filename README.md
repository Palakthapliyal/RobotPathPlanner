# Autonomous Robot Path Planner

An interactive C++17 pathfinding visualizer. Draw walls and mud on a grid, drag the start and goal around, and watch **BFS, Dijkstra, A\*** and **Greedy Best-First** search explore the map in real time while a robot drives the resulting route. A built-in benchmark compares all four algorithms on your map.

![Screenshot](docs/screenshot.png)

## Features

- **Four algorithms** behind one `PathFinder` interface (Strategy pattern): BFS, Dijkstra, A\*, Greedy Best-First
- **Weighted terrain**: empty (cost 1), mud (cost 5), walls (impassable). The robot physically slows down in mud
- **4-way or 8-way movement** with corner-cutting protection (no squeezing diagonally between two walls)
- **Four heuristics**: Manhattan, Euclidean, Chebyshev, Octile, with notes on when each is admissible
- **Search animation**: explored cells are shaded by expansion order, so you can *see* how each algorithm behaves
- **Live re-planning**: drag the start or goal, or paint walls, and the path updates instantly
- **Benchmark mode**: path cost, nodes expanded and average runtime for all four algorithms, best values highlighted
- **Map tools**: randomized maze generator (loops included), random terrain, save and load to a text file
- **Resizable window** with letterboxing, and a mouse-driven editor with brush drag (gap-free line painting)
- **Tested**: ~2,800 assertions covering optimality, edge cases, map I/O and maze solvability, run in CI on Linux, Windows and macOS

## What the algorithms show

On the map in the screenshot (mud everywhere, 4-way movement):

| Algorithm | Path cost | Nodes expanded | Notes |
|-----------|-----------|----------------|-------|
| BFS       | 108.0     | 991            | Fewest *steps*, but blind to mud, so it pays for it |
| Dijkstra  | **82.0**  | 985            | Optimal, explores in every direction |
| A\*       | **82.0**  | **540**        | Same optimal cost with far fewer expansions |
| Greedy    | 142.0     | **106**        | Very fast, but takes a poor route |

## Controls

| Input | Action |
|-------|--------|
| `1` `2` `3` `4` | Select BFS / Dijkstra / A\* / Greedy and run it |
| `Space` | Re-run the current algorithm with animation |
| `Enter` | Send the robot along the path |
| `H` | Cycle heuristic |
| `D` | Toggle diagonal movement (switches Manhattan to Octile so A\* stays optimal) |
| `Tab` | Cycle brush: Wall, Mud, Eraser |
| `B` | Benchmark all algorithms on the current map |
| `Up` / `Down` | Animation speed |
| `M` / `T` | Generate a maze / random terrain |
| `C` / `R` | Clear map / reset everything |
| `F5` / `F9` | Save / load `saved_map.txt` |
| Left-drag | Paint with the brush, or move the start / goal markers |
| Right-drag | Erase |

## Build and run

The GUI needs **SFML 3**. The core library and tests have no dependencies.

### Windows (MSYS2 UCRT64, what this project was developed with)

```bash
# in the MSYS2 UCRT64 shell, once
pacman -S mingw-w64-ucrt-x86_64-g++ mingw-w64-ucrt-x86_64-sfml
```

```powershell
.\build.ps1          # builds build\robot_gui.exe
.\build\robot_gui.exe
.\build.ps1 -Test    # builds and runs the unit tests
```

### CMake (Linux, macOS, Windows)

```bash
cmake -S . -B build
cmake --build build
./build/robot_gui

ctest --test-dir build --output-on-failure      # run tests
cmake -S . -B build -DRPP_BUILD_GUI=OFF         # core + tests only, no SFML needed
```

SFML 3 is available from Homebrew (`brew install sfml`), from MSYS2 (above), or can be built from source. Ubuntu's packaged SFML is still 2.x, so build SFML 3 from source on Linux.

The app looks for `assets/font.ttf` first and then falls back to a system font, so no font needs to be bundled.

## Project layout

```
include/rpp/      public headers of the core library
  types.h           Position, Terrain, SearchResult, enums
  grid.h            map + maze / random terrain generation
  pathfinder.h      PathFinder interface, neighbours, heuristics, helpers
  algorithms.h      BFS / Dijkstra / A* / Greedy classes
  map_io.h          save and load maps
src/core/         core implementation (no SFML dependency)
src/app.*         SFML visualizer: input, animation, rendering
src/main.cpp      entry point
tests/            dependency-free unit tests (run via CTest)
```

## Design notes

- **Core/GUI separation.** All search logic lives in `rpp_core`, a static library with no graphics dependency. That keeps it unit-testable and runnable headless in CI.
- **One engine for three algorithms.** Dijkstra, A\* and Greedy share a single best-first search that differs only in its priority function (`g`, `g+h`, `h`). BFS uses a plain queue.
- **Integer costs.** Step costs are scaled by 10 (straight = 10, diagonal = 14, about 10 x sqrt 2), so there is no floating-point drift in comparisons.
- **Admissible heuristics.** Manhattan overestimates diagonal moves, so with 8-way movement A\* can return a suboptimal path. The UI warns about it and `D` switches to Octile automatically. Tests verify A\* matches Dijkstra's optimum across 150 random maps in both movement modes.
- **Deterministic tie-breaking.** Equal-priority nodes prefer smaller `h`, then FIFO order, so results are reproducible.

## Complexity

With V cells and E moves per cell (4 or 8):

| Algorithm | Time | Optimal for cost? |
|-----------|------|-------------------|
| BFS | O(V + E) | Only with uniform costs |
| Dijkstra | O((V + E) log V) | Yes |
| A\* | O((V + E) log V), usually far fewer expansions | Yes, with an admissible heuristic |
| Greedy | O((V + E) log V) | No |

## Possible extensions

Jump Point Search, bidirectional A\*, dynamic obstacles with D\* Lite, and a ROS 2 or hardware-in-the-loop demo.

## License

MIT. See [LICENSE](LICENSE).
