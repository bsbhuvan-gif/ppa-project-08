import pygame, heapq, time
from collections import deque
pygame.init()
COLS, ROWS, C = 18, 14, 40
screen = pygame.display.set_mode((1000, 650))
pygame.display.set_caption("AI Robot Navigation Simulator")
clock = pygame.time.Clock()
font, sf, tf = pygame.font.SysFont("arial", 18), pygame.font.SysFont("arial", 15), pygame.font.SysFont("arial", 23, bold=True)
WHITE, BLACK, GREY, BLUE, GREEN, YELLOW = (255, 255, 255), (30, 30, 35), (210, 215, 220), (40, 110, 230), (40, 180, 90), (255, 205, 40)
LB, RED, DARK, ORANGE = (175, 220, 245), (220, 70, 70), (35, 45, 60), (240, 145, 50)
START, GOAL = (1, 1), (16, 11)
obs = {(3, 1), (3, 2), (3, 3), (3, 4), (5, 5), (6, 5), (7, 5), (8, 5), (10, 2), (10, 3), (10, 4), (12, 7), (13, 7), (14, 7), (6, 9), (7, 9), (8, 9), (14, 10), (14, 11)}
S = {"algo": "BFS"}
def reset(): S.update(path=[], explored=[], robot=START, idx=0, frames=0, status="Ready", run=False, comp=None)
reset()
def nb(c):
    x, y = c
    return [p for p in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)) if 0 <= p[0] < COLS and 0 <= p[1] < ROWS and p not in obs]
def mk(p):
    out, e = [], GOAL
    while e is not None: out.append(e); e = p[e]
    return out[::-1]
def bfs():
    q, p, cells = deque([START]), {START: None}, []
    while q:
        cur = q.popleft(); cells.append(cur)
        if cur == GOAL: return mk(p), cells
        for n in nb(cur):
            if n not in p: p[n] = cur; q.append(n)
    return [], cells
def astar():
    h = lambda c: abs(c[0] - GOAL[0]) + abs(c[1] - GOAL[1])
    o, p, g, closed, cells = [(h(START), 0, START)], {START: None}, {START: 0}, set(), []
    while o:
        _, cost, cur = heapq.heappop(o)
        if cur in closed: continue
        closed.add(cur); cells.append(cur)
        if cur == GOAL: return mk(p), cells
        for n in nb(cur):
            if cost + 1 < g.get(n, float("inf")): g[n] = cost + 1; p[n] = cur; heapq.heappush(o, (cost + 1 + h(n), cost + 1, n))
    return [], cells
def calc(name):
    t = time.perf_counter()
    p, v = bfs() if name == "BFS" else astar()
    return {"path": p, "explored": v, "steps": len(p) - 1 if p else None, "cells": len(v), "time": (time.perf_counter() - t) * 1000}
def start():
    r = calc(S["algo"])
    S.update(path=r["path"], explored=r["explored"], robot=START, idx=0, frames=0, run=bool(r["path"]), status="Running" if r["path"] else "No path found")
def compare():
    c = {"BFS": calc("BFS"), "A*": calc("A*")}
    S.update(comp=c, run=False, robot=START, idx=0, frames=0, path=c[S["algo"]]["path"], explored=c[S["algo"]]["explored"], status="Comparison complete")
def pause():
    if S["path"]: S["run"] = not S["run"]; S["status"] = "Running" if S["run"] else "Paused"
def setalgo(a): S["algo"] = a; reset()
def T(t, x, y, c=BLACK, f=sf): screen.blit(f.render(str(t), True, c), (x, y))
B = {"BFS": pygame.Rect(755, 95, 95, 35), "A*": pygame.Rect(860, 95, 95, 35), "Find Path / Start": pygame.Rect(755, 140, 200, 35),
     "Compare BFS vs A*": pygame.Rect(755, 185, 200, 35), "Pause / Resume": pygame.Rect(755, 230, 200, 35), "Reset": pygame.Rect(755, 275, 200, 35)}
ACT = {"BFS": lambda: setalgo("BFS"), "A*": lambda: setalgo("A*"), "Find Path / Start": start, "Compare BFS vs A*": compare, "Pause / Resume": pause, "Reset": reset}
def grid():
    ex, pa = set(S["explored"]), set(S["path"])
    for y in range(ROWS):
        for x in range(COLS):
            c, r = (x, y), pygame.Rect(x * C, y * C, C, C)
            pygame.draw.rect(screen, GREEN if c == START else RED if c == GOAL else DARK if c in obs else YELLOW if c in pa else LB if c in ex else WHITE, r)
            pygame.draw.rect(screen, GREY, r, 1)
    p = (S["robot"][0] * C + C // 2, S["robot"][1] * C + C // 2)
    pygame.draw.circle(screen, BLUE, p, 13); pygame.draw.circle(screen, WHITE, p, 13, 2)
def comparison():
    T("BFS vs A* RESULTS", 755, 390, ORANGE, font)
    c = S["comp"]
    if c is None: T("Click Compare to test", 755, 420); T("both algorithms.", 755, 442); return
    T("Metric", 755, 422); T("BFS", 855, 422, BLUE); T("A*", 925, 422, ORANGE)
    for i, (lab, k) in enumerate((("Steps", "steps"), ("Cells", "cells"), ("Time", "time"))):
        T(lab, 755, 450 + i * 30)
        for x, n in ((855, "BFS"), (925, "A*")):
            v = c[n][k]
            T("N/A" if v is None else f"{v:.2f}" if k == "time" else v, x, 450 + i * 30)
    T("Same grid and obstacles", 755, 555, GREEN)
def panel():
    pygame.draw.rect(screen, (238, 242, 247), (740, 0, 260, 650))
    T("ROBOT NAVIGATION", 755, 18, DARK, tf); T("Choose an algorithm:", 755, 65)
    for l, r in B.items():
        pygame.draw.rect(screen, BLUE if l == S["algo"] else DARK, r, border_radius=7)
        im = sf.render(l, True, WHITE); screen.blit(im, im.get_rect(center=r.center))
    T("SIMULATION STATUS", 755, 325, DARK, font); T(S["status"], 755, 352, BLUE)
    comparison()
    for i, t in enumerate(("Click grid: add/remove", "obstacles | SPACE: start", "P: pause | R: reset")): T(t, 755, 585 + i * 20)
def click(pos):
    x, y = pos
    if x < COLS * C and y < ROWS * C:
        cell = (x // C, y // C)
        if cell not in (START, GOAL): obs.symmetric_difference_update({cell}); reset()
        return
    for l, r in B.items():
        if r.collidepoint(pos): ACT[l](); break
running = True
while running:
    clock.tick(60)
    for e in pygame.event.get():
        if e.type == pygame.QUIT: running = False
        elif e.type == pygame.MOUSEBUTTONDOWN: click(e.pos)
        elif e.type == pygame.KEYDOWN: {pygame.K_SPACE: start, pygame.K_p: pause, pygame.K_r: reset}.get(e.key, lambda: None)()
    if S["run"] and S["path"]:
        S["frames"] += 1
        if S["frames"] >= 12:
            S["frames"] = 0; S["idx"] += 1
            if S["idx"] >= len(S["path"]): S.update(idx=len(S["path"]) - 1, run=False, status="Goal reached")
            else: S["robot"] = S["path"][S["idx"]]
    screen.fill(WHITE); grid(); panel(); pygame.display.flip()
pygame.quit()`
#Disha – Frontend Setup and BFS Algorithm

#I worked on the first part of the project, starting with the basic setup of the AI Robot Navigation Simulator.

#I imported the required Python libraries, such as Pygame, Heapq, Time and Deque. I initialized Pygame and created the simulation window with its title, screen size and clock.

#I also defined the grid size, number of rows and columns, colours, starting position, goal position and default obstacles.

#After that, I created the reset function, which clears the previous path, explored cells and robot position and brings the simulation back to its initial state.

#I then worked on the neighbour function. It checks the four possible directions – left, right, up and down – and makes sure the robot does not move outside the grid or into an obstacle.

#I also created the path reconstruction function, which traces the path from the goal back to the starting point.

#Finally, I implemented the BFS (Breadth-First Search) algorithm. BFS uses a queue to explore the neighbouring cells level by level. It finds the shortest path in terms of the number of movements when all movements have equal cost.

#It also keeps track of the explored cells and reconstructs the final path from the starting point to the goal.


#Bhuvan – A* Algorithm and Simulation Logic

#I worked on the second part of the project, which mainly handles the A* algorithm, path calculation, robot movement and simulation controls.

#First, I implemented the A* algorithm. It uses a priority queue and the Manhattan distance heuristic to find an efficient path towards the goal. It calculates the movement cost and estimated remaining distance to decide which cell to explore next.

#I also created the calculation function, which runs the selected algorithm and records the path, explored cells, number of steps and execution time.

#Next, I implemented the start function, which calculates the path and starts the robot movement. I also added the comparison function to compare BFS and A* based on steps, explored cells and execution time.

#I created the pause and resume functions to control the robot movement and the algorithm selection function to switch between BFS and A*.

#Finally, I worked on the grid display, comparison panel, buttons, mouse and keyboard controls and the main simulation loop. These functions display the results and animate the robot step by step until it reaches the goal.
