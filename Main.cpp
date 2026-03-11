#include "DxLib.h"
#include <stdlib.h>
#include <time.h>
#include "Input.h"
#include <vector>
#include <queue>
#include <algorithm>

namespace
{
    const int BOX_SIZE = 30; // 画面に収まりやすくするため少し小さくしました

    const int MAZE_WIDTH = 41;  // 奇数である必要があります
    const int MAZE_HEIGHT = 21; // 奇数である必要があります

    const int WIN_WIDTH = MAZE_WIDTH * BOX_SIZE;
    const int WIN_HEIGHT = MAZE_HEIGHT * BOX_SIZE;

    const int WALL = 0;
    const int ROAD = 1;

    const int COLOR_WALL = GetColor(30, 30, 30);      // 壁：暗いグレー
    const int COLOR_ROAD = GetColor(255, 255, 255);   // 道：白
    const int COLOR_PATH = GetColor(255, 50, 50);     // 最短経路：赤
    const int COLOR_GOAL = GetColor(50, 255, 50);     // スタート・ゴール：緑

    int maze[MAZE_HEIGHT][MAZE_WIDTH];
    int dist[MAZE_HEIGHT][MAZE_WIDTH];
    bool isShortestPath[MAZE_HEIGHT][MAZE_WIDTH];
}

struct Point {
    int x, y;
};

struct Node {
    Point pos;
    int cost;
    // 優先度付きキュー用（コストが低い方を優先）
    bool operator>(const Node& other) const {
        return cost > other.cost;
    }
};

// --- ダイクストラ法による最短経路探索 ---
void solveDijkstra(Point start, Point goal) {
    for (int y = 0; y < MAZE_HEIGHT; y++) {
        for (int x = 0; x < MAZE_WIDTH; x++) {
            dist[y][x] = 1000000; // 無限大相当
            isShortestPath[y][x] = false;
        }
    }

    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
    static Point parent[MAZE_HEIGHT][MAZE_WIDTH];

    dist[start.y][start.x] = 0;
    pq.push({ start, 0 });

    int dx[] = { 0, 0, -1, 1 };
    int dy[] = { -1, 1, 0, 0 };

    while (!pq.empty()) {
        Node current = pq.top(); pq.pop();

        if (current.cost > dist[current.pos.y][current.pos.x]) continue;
        if (current.pos.x == goal.x && current.pos.y == goal.y) break;

        for (int i = 0; i < 4; i++) {
            int nx = current.pos.x + dx[i];
            int ny = current.pos.y + dy[i];

            if (nx >= 0 && nx < MAZE_WIDTH && ny >= 0 && ny < MAZE_HEIGHT && maze[ny][nx] == ROAD) {
                if (dist[ny][nx] > dist[current.pos.y][current.pos.x] + 1) {
                    dist[ny][nx] = dist[current.pos.y][current.pos.x] + 1;
                    parent[ny][nx] = current.pos;
                    pq.push({ {nx, ny}, dist[ny][nx] });
                }
            }
        }
    }

    // 経路の復元
    Point curr = goal;
    if (dist[goal.y][goal.x] < 1000000) {
        while (!(curr.x == start.x && curr.y == start.y)) {
            isShortestPath[curr.y][curr.x] = true;
            curr = parent[curr.y][curr.x];
        }
        isShortestPath[start.y][start.x] = true;
    }
}

// --- 穴掘り法（DFS）による迷路生成 ---
void generateMaze(int x, int y) {
    maze[y][x] = ROAD;

    int directions[4][2] = { {0,-2}, {0,2}, {-2,0}, {2,0} };
    int order[] = { 0, 1, 2, 3 };
    for (int i = 3; i > 0; i--) {
        int j = rand() % (i + 1);
        std::swap(order[i], order[j]);
    }

    for (int i = 0; i < 4; i++) {
        int dx = directions[order[i]][0];
        int dy = directions[order[i]][1];
        int nx = x + dx, ny = y + dy;

        if (nx > 0 && nx < MAZE_WIDTH - 1 && ny > 0 && ny < MAZE_HEIGHT - 1 && maze[ny][nx] == WALL) {
            maze[y + dy / 2][x + dx / 2] = ROAD;
            generateMaze(nx, ny);
        }
    }
}

void setupMaze() {
    for (int y = 0; y < MAZE_HEIGHT; y++)
        for (int x = 0; x < MAZE_WIDTH; x++)
            maze[y][x] = WALL;

    generateMaze(1, 1);
    // 生成後にダイクストラを実行（左上から右下へ）
    solveDijkstra({ 1, 1 }, { MAZE_WIDTH - 2, MAZE_HEIGHT - 2 });
}

void DxInit(HWND hWnd) {
    ChangeWindowMode(true);
    SetGraphMode(WIN_WIDTH, WIN_HEIGHT, 32);
    if (DxLib_Init() == -1) return;
    SetDrawScreen(DX_SCREEN_BACK);
    srand((unsigned int)time(NULL));
    Input::Initialize(GetMainWindowHandle());
}

int WINAPI WinMain(_In_ HINSTANCE hInstance, _In_opt_ HINSTANCE hPrevInstance, _In_ LPSTR lpCmdLine, _In_ int nCmdShow) {
    DxInit(NULL);
    setupMaze();

    while (ProcessMessage() == 0 && CheckHitKey(KEY_INPUT_ESCAPE) == 0) {
        ClearDrawScreen();
        Input::Update();

        if (Input::IsKeyDown(DIK_SPACE)) setupMaze();

        for (int y = 0; y < MAZE_HEIGHT; y++) {
            for (int x = 0; x < MAZE_WIDTH; x++) {
                int x1 = x * BOX_SIZE, y1 = y * BOX_SIZE;
                int x2 = x1 + BOX_SIZE, y2 = y1 + BOX_SIZE;

                // 基本の塗り（壁か道か）
                int color = (maze[y][x] == WALL) ? COLOR_WALL : COLOR_ROAD;
                DrawBox(x1, y1, x2, y2, color, TRUE);

                // 最短経路の描画
                if (isShortestPath[y][x]) {
                    DrawCircle(x1 + BOX_SIZE / 2, y1 + BOX_SIZE / 2, BOX_SIZE / 4, COLOR_PATH, TRUE);
                }
            }
        }

        DrawString(10, 10, "SPACE: 再生成 / ESC: 終了", GetColor(0, 255, 0));
        ScreenFlip();
    }

    Input::Release();
    DxLib_End();
    return 0;
}