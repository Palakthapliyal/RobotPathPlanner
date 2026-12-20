# Build helper for Windows + MSYS2 (UCRT64) + SFML 3.
#   pacman -S mingw-w64-ucrt-x86_64-sfml     (once, in the MSYS2 UCRT64 shell)
# Usage:   .\build.ps1          builds build\robot_gui.exe
#          .\build.ps1 -Test    builds and runs the unit tests instead
param([switch]$Test)

$ErrorActionPreference = "Stop"
New-Item -ItemType Directory -Force build | Out-Null

$core = Get-ChildItem src\core -Filter *.cpp | ForEach-Object { $_.FullName }

if ($Test) {
    g++ -std=c++17 -O2 -Wall -Wextra -Iinclude @core tests\test_main.cpp -o build\rpp_tests.exe
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    .\build\rpp_tests.exe
} else {
    g++ -std=c++17 -O2 -Wall -Wextra -Iinclude @core src\main.cpp src\app.cpp -o build\robot_gui.exe `
        -lsfml-graphics -lsfml-window -lsfml-system
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    Write-Host "Built build\robot_gui.exe  -  run it with: .\build\robot_gui.exe"
}
