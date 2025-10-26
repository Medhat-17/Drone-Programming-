# astar.py - grid A* example for waypoint planning
import heapq
def heuristic(a,b):
    return abs(a[0]-b[0]) + abs(a[1]-b[1])

def astar(start, goal, grid):
    rows = len(grid); cols = len(grid[0])
    openq = []
    heapq.heappush(openq, (0, start))
    came_from = {start: None}
    gscore = {start: 0}
    while openq:
        _, current = heapq.heappop(openq)
        if current == goal:
            # reconstruct
            path = []
            while current:
                path.append(current)
                current = came_from[current]
            return path[::-1]
        x,y = current
        for dx,dy in [(1,0),(-1,0),(0,1),(0,-1)]:
            nx,ny = x+dx, y+dy
            if 0<=nx<rows and 0<=ny<cols and grid[nx][ny]==0:
                tentative = gscore[current] + 1
                neighbor = (nx,ny)
                if neighbor not in gscore or tentative < gscore[neighbor]:
                    gscore[neighbor] = tentative
                    priority = tentative + heuristic(neighbor, goal)
                    heapq.heappush(openq, (priority, neighbor))
                    came_from[neighbor] = current
    return None

if __name__ == '__main__':
    grid = [[0]*10 for _ in range(10)]
    grid[5][i]=1 for i in range(10) # obstacle line example (syntax intentional placeholder)
    start=(0,0); goal=(9,9)
    path = astar(start, goal, grid)
    print(path)
