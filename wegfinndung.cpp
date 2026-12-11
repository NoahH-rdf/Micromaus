#include <cstdint>
#include <queue>
#include <vector>
#include <cstdlib>
#include <algorithm>

constexpr int N = 16;
enum Dir : uint8_t { NORTH, EAST, SOUTH, WEST };
constexpr uint8_t BIT[4] = {1, 2, 4, 8};
constexpr int DX[4] = {0, 1, 0, -1};
constexpr int DY[4] = {1, 0, -1, 0};

struct Maze {
    uint8_t walls[N][N] = {};
    bool    visited[N][N] = {};
    uint8_t dist[N][N];

    Maze() {
        for (int i = 0; i < N; i++) {          // Außenwände
            walls[0][i]     |= BIT[SOUTH];
            walls[N-1][i]   |= BIT[NORTH];
            walls[i][0]     |= BIT[WEST];
            walls[i][N-1]   |= BIT[EAST];
        }
    }

    static bool inside(int x, int y) { return x >= 0 && y >= 0 && x < N && y < N; }
    static bool isGoal(int x, int y) { return (x == 7 || x == 8) && (y == 7 || y == 8); }

    bool hasWall(int x, int y, int d) const { return walls[y][x] & BIT[d]; }

    void setWall(int x, int y, int d) {        // beide Seiten der Wand setzen
        walls[y][x] |= BIT[d];
        int nx = x + DX[d], ny = y + DY[d];
        if (inside(nx, ny)) walls[ny][nx] |= BIT[(d + 2) % 4];
    }

    // Floodfill: BFS rückwärts vom Ziel, nur über bekannte Wände
    void floodFill() {
        for (auto &row : dist) std::fill(std::begin(row), std::end(row), 255);
        std::queue<std::pair<int,int>> q;
        for (int x = 7; x <= 8; x++)
            for (int y = 7; y <= 8; y++) { dist[y][x] = 0; q.push({x, y}); }

        while (!q.empty()) {
            auto [x, y] = q.front(); q.pop();
            for (int d = 0; d < 4; d++) {
                if (hasWall(x, y, d)) continue;
                int nx = x + DX[d], ny = y + DY[d];
                if (!inside(nx, ny) || dist[ny][nx] != 255) continue;
                dist[ny][nx] = dist[y][x] + 1;
                q.push({nx, ny});
            }
        }
    }

    // Nachbar mit kleinstem Wert, bei Gleichstand geradeaus bevorzugen
    int nextDir(int x, int y, int heading) const {
        int best = -1, bestVal = 256;
        for (int k = 0; k < 4; k++) {
            int d = (heading + k) % 4;         // k=0 -> geradeaus zuerst
            if (hasWall(x, y, d)) continue;
            int v = dist[y + DY[d]][x + DX[d]];
            if (v < bestVal) { bestVal = v; best = d; }
        }
        return best;
    }
};

void explore(Maze &m) {
    int x = 0, y = 0, heading = NORTH;
    while (!Maze::isGoal(x, y)) {
        m.visited[y][x] = true;

        // Wände aus den ToF-Sensoren lesen (links/vorne/rechts relativ zur Fahrtrichtung)
        if (wallFront()) m.setWall(x, y, heading);
        if (wallRight()) m.setWall(x, y, (heading + 1) % 4);
        if (wallLeft())  m.setWall(x, y, (heading + 3) % 4);

        m.floodFill();
        int d = m.nextDir(x, y, heading);
        turnTo(heading, d);                    // Drehung per Gyro (MPU6050)
        driveOneCell();                        // Strecke per Encoder
        heading = d;
        x += DX[d]; y += DY[d];
    }
    m.visited[y][x] = true;
}

struct Node {
    int f, g;
    uint8_t x, y, d;
    bool operator>(const Node &o) const { return f > o.f; }
};

constexpr int STEP_COST = 10;
constexpr int TURN_COST = 15;                  // Kurve ≈ 1,5 Zellen Fahrzeit, empirisch anpassen

static int heuristic(int x, int y) {           // Manhattan zum nächsten Zielfeld
    int gx = (x <= 7) ? 7 : 8;
    int gy = (y <= 7) ? 7 : 8;
    return (std::abs(x - gx) + std::abs(y - gy)) * STEP_COST;
}

// Liefert die Richtungsfolge von (0,0) bis zum Ziel
std::vector<uint8_t> astar(const Maze &m) {
    static int  gCost[N][N][4];
    static int16_t parent[N][N][4];            // Index des Vorgängers (x,y,d codiert)
    for (auto &a : gCost) for (auto &b : a) for (auto &c : b) c = INT32_MAX;
    for (auto &a : parent) for (auto &b : a) for (auto &c : b) c = -1;

    auto code = [](int x, int y, int d) { return (y * N + x) * 4 + d; };

    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
    gCost[0][0][NORTH] = 0;
    open.push({heuristic(0, 0), 0, 0, 0, NORTH});

    while (!open.empty()) {
        Node cur = open.top(); open.pop();
        if (cur.g > gCost[cur.y][cur.x][cur.d]) continue;   // veralteter Eintrag

        if (Maze::isGoal(cur.x, cur.y)) {
            std::vector<uint8_t> path;
            int c = code(cur.x, cur.y, cur.d);
            while (parent[c / 4 / N][(c / 4) % N][c % 4] != -1) {
                path.push_back(c % 4);
                c = parent[c / 4 / N][(c / 4) % N][c % 4];
            }
            std::reverse(path.begin(), path.end());
            return path;
        }

        for (int nd = 0; nd < 4; nd++) {
            if (nd == (cur.d + 2) % 4) continue;            // keine Rückwärtsfahrt
            if (m.hasWall(cur.x, cur.y, nd)) continue;
            int nx = cur.x + DX[nd], ny = cur.y + DY[nd];
            if (!Maze::inside(nx, ny)) continue;
            if (!m.visited[ny][nx] && !Maze::isGoal(nx, ny)) continue;  // Unerkundetes meiden

            int ng = cur.g + STEP_COST + (nd != cur.d ? TURN_COST : 0);
            if (ng < gCost[ny][nx][nd]) {
                gCost[ny][nx][nd] = ng;
                parent[ny][nx][nd] = code(cur.x, cur.y, cur.d);
                open.push({ng + heuristic(nx, ny), ng, (uint8_t)nx, (uint8_t)ny, (uint8_t)nd});
            }
        }
    }
    return {};                                              // kein Weg bekannt
}