# Which test is flashed:
#   "main.cpp"      - straight-line test: automatic start, line following and BOOT stop
#   "maze_test.cpp" - maze run (line following + nodes + left/right-hand rule)
set(TEST_MAIN "main.cpp")

# WiFi, server and remote modules stay in src/ but are not compiled yet.
idf_component_register(
    SRCS ${TEST_MAIN} "Esp32Hal.cpp" "SensorSystem.cpp" "MotorController.cpp"
         "LineFollower.cpp" "track-trace.cpp" "MazeExplorer.cpp" "RouteManager.cpp"
    INCLUDE_DIRS ".." "../include"
    REQUIRES driver nvs_flash esp_timer)
