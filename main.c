#include <stdio.h>
#include <stdlib.h>
#include <limits.h>
#include <time.h>

#define N 10   // use 70 for real case

int grid[N][N];

// Directions (4-way movement)
int dx[] = {-1, 1, 0, 0};
int dy[] = {0, 0, -1, 1};

// Manhattan heuristic
int heuristic(int x1, int y1, int x2, int y2) {
    return abs(x1 - x2) + abs(y1 - y2);
}

// Check valid cell
int isValid(int x, int y) {
    return (x >= 0 && x < N && y >= 0 && y < N && grid[x][y] == 0);
}

// A* (returns next step toward goal)
int aStar(int sx, int sy, int gx, int gy, int *nx, int *ny) {
    int dist[N][N];
    int visited[N][N] = {0};

    for(int i=0;i<N;i++)
        for(int j=0;j<N;j++)
            dist[i][j] = INT_MAX;

    dist[sx][sy] = 0;

    while(1) {
        int min = INT_MAX, x = -1, y = -1;

        // Find lowest cost node
        for(int i=0;i<N;i++) {
            for(int j=0;j<N;j++) {
                if(!visited[i][j] && dist[i][j] < min) {
                    min = dist[i][j];
                    x = i; y = j;
                }
            }
        }

        if(x == -1) return 0; // no path
        if(x == gx && y == gy) break;

        visited[x][y] = 1;

        for(int i=0;i<4;i++) {
            int nx1 = x + dx[i];
            int ny1 = y + dy[i];

            if(isValid(nx1, ny1)) {
                int newCost = dist[x][y] + 1;
                if(newCost < dist[nx1][ny1]) {
                    dist[nx1][ny1] = newCost;
                }
            }
        }
    }

    // Find next step (simple greedy backtracking)
    int x = gx, y = gy;
    while(!(x == sx && y == sy)) {
        for(int i=0;i<4;i++) {
            int px = x + dx[i];
            int py = y + dy[i];

            if(px>=0 && px<N && py>=0 && py<N &&
               dist[px][py] == dist[x][y] - 1) {
                if(px == sx && py == sy) {
                    *nx = x;
                    *ny = y;
                    return 1;
                }
                x = px;
                y = py;
                break;
            }
        }
    }
    return 0;
}

// Simulate dynamic obstacle appearance
void addDynamicObstacle() {
    int x = rand() % N;
    int y = rand() % N;

    if(grid[x][y] == 0) {
        grid[x][y] = 1;
        printf("New obstacle at (%d, %d)\n", x, y);
    }
}

// Print grid
void printGrid(int sx, int sy, int gx, int gy) {
    for(int i=0;i<N;i++) {
        for(int j=0;j<N;j++) {
            if(i==sx && j==sy) printf("S ");
            else if(i==gx && j==gy) printf("G ");
            else if(grid[i][j]==1) printf("X ");
            else printf(". ");
        }
        printf("\n");
    }
    printf("\n");
}

int main() {
    srand(time(0));

    // Initialize grid (0 = free)
    for(int i=0;i<N;i++)
        for(int j=0;j<N;j++)
            grid[i][j] = 0;

    int sx = 0, sy = 0;
    int gx = 9, gy = 9;

    printf("Initial Grid:\n");
    printGrid(sx, sy, gx, gy);

    while(!(sx == gx && sy == gy)) {

        int nx, ny;

        // Plan next move
        if(!aStar(sx, sy, gx, gy, &nx, &ny)) {
            printf("No path found!\n");
            return 0;
        }

        // Move UGV
        sx = nx;
        sy = ny;

        printf("UGV moved to (%d, %d)\n", sx, sy);

        // Random dynamic obstacle appears
        if(rand() % 3 == 0) {
            addDynamicObstacle();
        }

        printGrid(sx, sy, gx, gy);
    }

    printf("Goal reached successfully!\n");
    return 0;
}
