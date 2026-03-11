#include "DxLib.h"
#include <stdlib.h>
#include <time.h>
#include "Input.h"
#include <vector>
#include <queue>
#include <algorithm>
#include <string>

namespace
{
    const int BOX_SIZE = 25;
    const int MAZE_WIDTH = 41;
    const int MAZE_HEIGHT = 21;

    const int WIN_WIDTH = MAZE_WIDTH * BOX_SIZE;
    const int WIN_HEIGHT = MAZE_HEIGHT * BOX_SIZE + 80; // UIスペースを広く

    const int WALL = 0;
    const int ROAD = 1;

    enum Algorithm { DFS, BFS, DIJKSTRA, ASTAR };
    Algorithm currentAlgo = DFS;

    int maze[MAZE_HEIGHT][MAZE_WIDTH];
    bool isShortestPath[MAZE_HEIGHT][MAZE_WIDTH];

    // プレイヤー情報
    int playerX = 1, playerY = 1;
    bool goalReached = false;

    const int COLOR_WALL = GetColor(15, 15, 25);
    const int COLOR_ROAD = GetColor(245, 245, 245);
    const int COLOR_PATH = GetColor(255, 100, 100);    // AIの最短経路
    const int COLOR_PLAYER = GetColor(50, 150, 255);   // プレイヤー（青）
    const int COLOR_GOAL = GetColor(255, 200, 0);      // ゴール（金）
}

struct Point { int x, y; bool operator==(const Point& o) const { return x == o.x && y == o.y; } };

// --- ダイクストラ法（AI解答） ---
void solveDijkstra() {
    Point start = { 1, 1 }, goal = { MAZE_WIDTH - 2, MAZE_HEIGHT - 2 };
    int dist[MAZE_HEIGHT][MAZE_WIDTH];
    static Point parent[MAZE_HEIGHT][MAZE_WIDTH];
    for (int y = 0; y < MAZE_HEIGHT; y++) {
        for (int x = 0; x < MAZE_WIDTH; x++) {
            dist[y][x] = 1000000;
            isShortestPath[y][x] = false;
        }
    }
    struct Node { Point pos; int cost; bool operator>(const Node& o) const { return cost > o.cost; } };
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
    dist[start.y][start.x] = 0; pq.push({ start, 0 });
    int dx[] = { 0, 0, -1, 1 }, dy[] = { -1, 1, 0, 0 };
    while (!pq.empty()) {
        Node curr = pq.top(); pq.pop();
        if (curr.cost > dist[curr.pos.y][curr.pos.x]) continue;
        for (int i = 0; i < 4; i++) {
            int nx = curr.pos.x + dx[i], ny = curr.pos.y + dy[i];
            if (nx >= 0 && nx < MAZE_WIDTH && ny >= 0 && ny < MAZE_HEIGHT && maze[ny][nx] == ROAD) {
                if (dist[ny][nx] > dist[curr.pos.y][curr.pos.x] + 1) {
                    dist[ny][nx] = dist[curr.pos.y][curr.pos.x] + 1;
                    parent[ny][nx] = curr.pos;
                    pq.push({ {nx, ny}, dist[ny][nx] });
                }
            }
        }
    }
    Point p = goal;
    if (dist[goal.y][goal.x] < 1000000) {
        while (!(p.x == start.x && p.y == start.y)) {
            isShortestPath[p.y][p.x] = true;
            p = parent[p.y][p.x];
        }
        isShortestPath[start.y][start.x] = true;
    }
}

// --- 迷路生成（アルゴリズム切り替え用） ---
void genDFS(int x, int y) {
    maze[y][x] = ROAD;
    int dirs[4][2] = { {0,-2},{0,2},{-2,0},{2,0} }, order[] = { 0,1,2,3 };
    for (int i = 3; i > 0; i--) { int j = rand() % (i + 1); std::swap(order[i], order[j]); }
    for (int i = 0; i < 4; i++) {
        int nx = x + dirs[order[i]][0], ny = y + dirs[order[i]][1];
        if (nx > 0 && nx < MAZE_WIDTH - 1 && ny > 0 && ny < MAZE_HEIGHT - 1 && maze[ny][nx] == WALL) {
            maze[y + dirs[order[i]][1] / 2][x + dirs[order[i]][0] / 2] = ROAD;
            genDFS(nx, ny);
        }
    }
}

void genBFS() {
    std::vector<Point> q; maze[1][1] = ROAD; q.push_back({ 1, 1 });
    while (!q.empty()) {
        int idx = rand() % q.size(); Point p = q[idx];
        int dirs[4][2] = { {0,-2},{0,2},{-2,0},{2,0} }; bool found = false;
        std::random_shuffle(dirs, dirs + 4);
        for (int i = 0; i < 4; i++) {
            int nx = p.x + dirs[i][0], ny = p.y + dirs[i][1];
            if (nx > 0 && nx < MAZE_WIDTH - 1 && ny > 0 && ny < MAZE_HEIGHT - 1 && maze[ny][nx] == WALL) {
                maze[ny][nx] = ROAD; maze[p.y + dirs[i][1] / 2][p.x + dirs[i][0] / 2] = ROAD;
                q.push_back({ nx, ny }); found = true; break;
            }
        }
        if (!found) q.erase(q.begin() + idx);
    }
}

void genDijkstraOrAStar(bool isAStar) {
    struct Edge { Point from, to; float s; bool operator>(const Edge& o) const { return s > o.s; } };
    std::priority_queue<Edge, std::vector<Edge>, std::greater<Edge>> pq;
    maze[1][1] = ROAD;
    auto add = [&](int x, int y) {
        int dx[] = { 0,0,-2,2 }, dy[] = { -2,2,0,0 };
        for (int i = 0; i < 4; i++) {
            int nx = x + dx[i], ny = y + dy[i];
            if (nx > 0 && nx < MAZE_WIDTH - 1 && ny > 0 && ny < MAZE_HEIGHT - 1 && maze[ny][nx] == WALL) {
                float h = isAStar ? (float)(abs(MAZE_WIDTH - 2 - nx) + abs(MAZE_HEIGHT - 2 - ny)) : 0;
                pq.push({ {x,y}, {nx,ny}, (float)(rand() % 50) + h });
            }
        }
        };
    add(1, 1);
    while (!pq.empty()) {
        Edge e = pq.top(); pq.pop(); if (maze[e.to.y][e.to.x] == ROAD) continue;
        maze[e.to.y][e.to.x] = ROAD; maze[(e.from.y + e.to.y) / 2][(e.from.x + e.to.x) / 2] = ROAD;
        add(e.to.x, e.to.y);
    }
}

void resetGame() {
    for (int y = 0; y < MAZE_HEIGHT; y++) for (int x = 0; x < MAZE_WIDTH; x++) maze[y][x] = WALL;
    if (currentAlgo == DFS) genDFS(1, 1);
    else if (currentAlgo == BFS) genBFS();
    else if (currentAlgo == DIJKSTRA) genDijkstraOrAStar(false);
    else if (currentAlgo == ASTAR) genDijkstraOrAStar(true);
    solveDijkstra();
    playerX = 1; playerY = 1; goalReached = false;
}

int WINAPI WinMain(_In_ HINSTANCE h, _In_opt_ HINSTANCE hp, _In_ LPSTR lp, _In_ int n) {
    ChangeWindowMode(TRUE); SetGraphMode(WIN_WIDTH, WIN_HEIGHT, 32);
    if (DxLib_Init() == -1) return -1;
    SetDrawScreen(DX_SCREEN_BACK); srand((unsigned)time(NULL));
    Input::Initialize(GetMainWindowHandle());
    resetGame();

    while (ProcessMessage() == 0 && !CheckHitKey(KEY_INPUT_ESCAPE)) {
        ClearDrawScreen(); Input::Update();

        // モード切替
        if (Input::IsKeyDown(DIK_1)) { currentAlgo = DFS; resetGame(); }
        if (Input::IsKeyDown(DIK_2)) { currentAlgo = BFS; resetGame(); }
        if (Input::IsKeyDown(DIK_3)) { currentAlgo = DIJKSTRA; resetGame(); }
        if (Input::IsKeyDown(DIK_4)) { currentAlgo = ASTAR; resetGame(); }
        if (Input::IsKeyDown(DIK_R)) resetGame();

        // プレイヤー移動
        if (!goalReached) {
            int nextX = playerX, nextY = playerY;
            if (Input::IsKeyDown(DIK_UP))    nextY--;
            if (Input::IsKeyDown(DIK_DOWN))  nextY++;
            if (Input::IsKeyDown(DIK_LEFT))  nextX--;
            if (Input::IsKeyDown(DIK_RIGHT)) nextX++;
            if (maze[nextY][nextX] == ROAD) { playerX = nextX; playerY = nextY; }
            if (playerX == MAZE_WIDTH - 2 && playerY == MAZE_HEIGHT - 2) goalReached = true;
        }

        // 描画
        for (int y = 0; y < MAZE_HEIGHT; y++) {
            for (int x = 0; x < MAZE_WIDTH; x++) {
                int c = (maze[y][x] == WALL) ? COLOR_WALL : COLOR_ROAD;
                DrawBox(x * BOX_SIZE, y * BOX_SIZE, (x + 1) * BOX_SIZE, (y + 1) * BOX_SIZE, c, TRUE);
                if (isShortestPath[y][x])
                    DrawBox(x * BOX_SIZE + 10, y * BOX_SIZE + 10, (x + 1) * BOX_SIZE - 10, (y + 1) * BOX_SIZE - 10, COLOR_PATH, TRUE);
            }
        }
        // ゴールとプレイヤー
        DrawBox((MAZE_WIDTH - 2) * BOX_SIZE + 2, (MAZE_HEIGHT - 2) * BOX_SIZE + 2, (MAZE_WIDTH - 1) * BOX_SIZE - 2, (MAZE_HEIGHT - 1) * BOX_SIZE - 2, COLOR_GOAL, TRUE);
        DrawCircle(playerX * BOX_SIZE + BOX_SIZE / 2, playerY * BOX_SIZE + BOX_SIZE / 2, BOX_SIZE / 3, COLOR_PLAYER, TRUE);

        // UI
        std::string names[] = { "DFS (穴掘り)", "BFS (広がり)", "Dijkstra (重み)", "A* (ゴールバイアス)" };
        DrawFormatString(20, WIN_HEIGHT - 70, GetColor(255, 255, 255), "MODE: %s  [1-4]: 変更  [R]: 再生成", names[currentAlgo].c_str());
        DrawString(20, WIN_HEIGHT - 40, "矢印キーで移動! 赤い道(AIの最適解)より早く着けるかな？", GetColor(200, 200, 200));
        if (goalReached) DrawString(WIN_WIDTH / 2 - 50, WIN_HEIGHT / 2 - 20, "GOAL!! Press R to Restart", GetColor(255, 255, 0));

        ScreenFlip();
    }
    DxLib_End(); return 0;
}