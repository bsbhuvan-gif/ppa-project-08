ROBOT_ICON = "🤖"
import streamlit as st
import heapq
import time
import csv
import io
from collections import deque

st.set_page_config(page_title="PATH PLANNING VISUALIZER", layout="wide")

ROWS, COLS = 14, 18
START, GOAL = (1, 1), (11, 16)
LIDAR_RANGE = 5

DEFAULT_OBS = {
    (3, 1), (3, 2), (3, 3), (3, 4),
    (6, 5), (7, 5), (8, 5), (9, 5),
    (12, 7), (12, 8), (12, 9)
}

if "obs" not in st.session_state:
    st.session_state.obs = DEFAULT_OBS.copy()

if "results" not in st.session_state:
    st.session_state.results = {}

if "robot_pos" not in st.session_state:
    st.session_state.robot_pos = START

if "notice" not in st.session_state:
    st.session_state.notice = ""

if "scan" not in st.session_state:
    st.session_state.scan = None

st.title("🤖 PATH PLANNING VISUALIZER DASHBOARD")
st.write("Robot navigation using BFS, A* and simulated LiDAR.")


# SIDEBAR

with st.sidebar:
    st.header("⚙️ Controls")

    algo = st.selectbox("Choose Algorithm", ["BFS", "A*"])

    row = st.number_input("Obstacle Row", 0, ROWS - 1, 5)
    col = st.number_input("Obstacle Column", 0, COLS - 1, 5)

    add_clicked = st.button("➕ Add Obstacle", use_container_width=True)
    remove_clicked = st.button("➖ Remove Obstacle", use_container_width=True)
    reset_clicked = st.button("🔄 Reset Obstacles", use_container_width=True)


# OBSTACLE CONTROLS

if add_clicked:
    p = (int(row), int(col))

    if p in (START, GOAL):
        st.session_state.notice = "Cannot block Start or Goal."
    elif p in st.session_state.obs:
        st.session_state.notice = "Obstacle already exists."
    else:
        st.session_state.obs.add(p)
        st.session_state.notice = "Obstacle added!"

    st.session_state.results = {}
    st.session_state.scan = None

if remove_clicked:
    p = (int(row), int(col))

    if p in st.session_state.obs:
        st.session_state.obs.remove(p)
        st.session_state.notice = "Obstacle removed!"
    else:
        st.session_state.notice = "No obstacle at this position."

    st.session_state.results = {}
    st.session_state.scan = None

if reset_clicked:
    st.session_state.obs = DEFAULT_OBS.copy()
    st.session_state.results = {}
    st.session_state.robot_pos = START
    st.session_state.scan = None
    st.session_state.notice = "Obstacles reset."

if st.session_state.notice:
    st.sidebar.info(st.session_state.notice)


# BFS AND A* PATHFINDING

def find_path(algo):
    obstacles = st.session_state.obs
    start_time = time.perf_counter()

    parent = {}
    explored = set()

    def neighbors(p):
        r, c = p
        points = [
            (r + 1, c), (r - 1, c),
            (r, c + 1), (r, c - 1)
        ]

        return [
            n for n in points
            if 0 <= n[0] < ROWS
            and 0 <= n[1] < COLS
            and n not in obstacles
        ]

    if algo == "BFS":
        queue = deque([START])
        seen = {START}

        while queue:
            p = queue.popleft()
            explored.add(p)

            if p == GOAL:
                break

            for n in neighbors(p):
                if n not in seen:
                    seen.add(n)
                    parent[n] = p
                    queue.append(n)

    else:
        queue = [(0, 0, START)]
        cost = {START: 0}

        while queue:
            _, g, p = heapq.heappop(queue)

            if g != cost[p] or p in explored:
                continue

            explored.add(p)

            if p == GOAL:
                break

            for n in neighbors(p):
                new_g = g + 1

                if new_g < cost.get(n, float("inf")):
                    cost[n] = new_g
                    parent[n] = p

                    h = abs(n[0] - GOAL[0]) + abs(n[1] - GOAL[1])
                    heapq.heappush(queue, (new_g + h, new_g, n))

    path = []

    if GOAL in explored:
        p = GOAL

        while p != START:
            path.append(p)
            p = parent[p]

        path.append(START)
        path.reverse()

    elapsed = (time.perf_counter() - start_time) * 1000

    return {
        "path": path,
        "explored": explored,
        "steps": len(path) - 1 if path else 0,
        "cells": len(explored),
        "time": round(elapsed, 3)
    }


# SIMULATED LIDAR

def lidar_scan(position):
    obstacles = st.session_state.obs
    scanned = set()
    detected = {}

    r, c = position

    directions = [
        (-1, 0), (1, 0), (0, -1), (0, 1),
        (-1, -1), (-1, 1), (1, -1), (1, 1)
    ]

    for dr, dc in directions:
        for distance in range(1, LIDAR_RANGE + 1):
            nr = r + dr * distance
            nc = c + dc * distance

            if not (0 <= nr < ROWS and 0 <= nc < COLS):
                break

            p = (nr, nc)
            scanned.add(p)

            if p in obstacles:
                detected[p] = distance
                break

    return {"scanned": scanned, "detected": detected}


# DRAW GRID AS AN HTML TABLE

def draw_grid(result, robot_pos=None, lidar_data=None):
    obstacles = st.session_state.obs
    path = set(result.get("path", []))
    explored = result.get("explored", set())

    scanned = set()
    detected = {}

    if lidar_data:
        scanned = lidar_data["scanned"]
        detected = lidar_data["detected"]

    html = """
    <table style="border-collapse:separate;border-spacing:3px;">
    """

    for r in range(ROWS):
        html += "<tr>"

        for c in range(COLS):
            p = (r, c)
            color = "white"
            symbol = ""

            if p == robot_pos:
                color = "#ffe0a3"
                symbol = "🤖"
            elif p == START:
                color = "#27ae60"
                symbol = "S"
            elif p == GOAL:
                color = "#e74c3c"
                symbol = "G"
            elif p in detected:
                color = "#ff5555"
                symbol = "⚠"
            elif p in obstacles:
                color = "#333333"
                symbol = "#"
            elif p in scanned:
                color = "#85e5f5"
                symbol = "·"
            elif p in path:
                color = "#f1c40f"
                symbol = "*"
            elif p in explored:
                color = "#85c1e9"
                symbol = "+"

            html += (
                f'<td style="width:34px;height:34px;'
                f'min-width:34px;text-align:center;vertical-align:middle;'
                f'border:1px solid #aaa;border-radius:4px;'
                f'background:{color};color:#222;font-weight:bold;'
                f'font-size:17px;padding:0;">'
                f'{symbol}</td>'
            )

        html += "</tr>"

    html += "</table>"
    return html


# MAIN DASHBOARD

left, right = st.columns([3, 1])

with left:
    st.subheader("🗺️ Robot Grid")

    if st.button("Find Path", type="primary"):
        st.session_state.results[algo] = find_path(algo)
        st.session_state.robot_pos = START
        st.session_state.scan = None

    current = st.session_state.results.get(algo, {})

    grid = st.empty()

    grid.markdown(
        draw_grid(current, st.session_state.robot_pos,
                  st.session_state.scan),
        unsafe_allow_html=True
    )

    st.caption("S = Start | G = Goal | # = Obstacle")
    st.caption("* = Path | + = Explored | 🤖 = Robot")
    st.caption("Blue = LiDAR scanned area | ⚠ = Detected obstacle")

    if st.button("📡 Scan with LiDAR"):
        scan = lidar_scan(st.session_state.robot_pos)
        st.session_state.scan = scan

        grid.markdown(
            draw_grid(current, st.session_state.robot_pos, scan),
            unsafe_allow_html=True
        )

        st.success("LiDAR scan completed!")

        if scan["detected"]:
            st.write("Detected obstacles:")
            for p, distance in scan["detected"].items():
                st.write(
                    f"Row {p[0]}, Column {p[1]}: {distance} cells away"
                )
        else:
            st.info("No obstacles detected in scanned directions.")

    if current and current["path"]:
        if st.button("🚀 Move Robot"):
            for position in current["path"]:
                st.session_state.robot_pos = position
                scan = lidar_scan(position)
                st.session_state.scan = scan

                grid.markdown(
                    draw_grid(current, position, scan),
                    unsafe_allow_html=True
                )

                time.sleep(0.12)

            st.success("Robot reached the goal!")

    elif current:
        st.error("No path found. Remove some obstacles.")


# PERFORMANCE AND COMPARISON

with right:
    st.subheader("📊 Performance")

    if st.button("Compare BFS vs A*"):
        st.session_state.results["BFS"] = find_path("BFS")
        st.session_state.results["A*"] = find_path("A*")

    current = st.session_state.results.get(algo)
    results = st.session_state.results

    if current:
        st.metric("Path Steps", current["steps"])
        st.metric("Cells Explored", current["cells"])
        st.metric("Time (ms)", current["time"])

    if "BFS" in results and "A*" in results:
        bfs = results["BFS"]
        astar = results["A*"]

        st.subheader("Algorithm Comparison")

        st.table({
            "Metric": ["Path Steps", "Cells Explored", "Time (ms)"],
            "BFS": [bfs["steps"], bfs["cells"], bfs["time"]],
            "A*": [astar["steps"], astar["cells"], astar["time"]]
        })

        st.bar_chart({
            "BFS": [bfs["cells"]],
            "A*": [astar["cells"]]
        })

        file = io.StringIO()
        writer = csv.writer(file)

        writer.writerow([
            "Algorithm", "Path Steps", "Cells Explored", "Time (ms)"
        ])

        for name in ["BFS", "A*"]:
            data = results[name]
            writer.writerow([
                name, data["steps"], data["cells"], data["time"]
            ])

        st.download_button(
            "Download Comparison CSV",
            file.getvalue(),
            "robot_comparison.csv"
        )
         #Mithra.L
#I worked on the part the user actually sees and uses. 
#I set up the page layout and title, then built the sidebar where the user picks BFS or A*, enters a row and column, and clicks the add, remove or reset buttons. 
#They also wrote the draw_grid function, which turns the grid data into a coloured table. Each cell gets its own colour and symbol, so the start, goal, obstacles, robot, path, explored cells and LiDAR scanned area are all easy to tell apart.  
#On the main screen they built the Find Path button, the legend, the Scan with LiDAR button that lists the obstacles it detects, and the Move Robot button, which animates the robot step by step along the path while scanning at each position.
#The right side of the dashboard is also theirs. 
#It shows the performance numbers for the chosen algorithm and the BFS vs A* comparison, with a table, a bar chart of explored cells and a button to download the results as a CSV file.

#Vasanth Kumar:
#I worked on the logic side of the project, everything that happens behind the screen.
#I started by setting up the basics of the program: the size of the grid, the start and goal positions, the default obstacles and the LiDAR range.
#I also set up the session state, which lets the app remember the obstacles, results and robot position every time a button is clicked. 
#After that they wrote the obstacle handling for adding, removing and resetting obstacles. 
#It stops the user from blocking the start or goal, and it clears old results whenever the map changes, since an old path may no longer be valid. 
#The biggest part of My work is the find_path function, which has both the BFS and A* algorithms. 
#BFS searches layer by layer using a queue, while A* uses a priority queue and a distance estimate to move toward the goal faster. 
#Both rebuild the final path from the goal back to the start and return the path, the explored cells, the number of steps and the time taken. 
#I also wrote the lidar_scan function. 
#It checks eight directions around the robot up to five cells away, marks the cells it scanned, and stops a direction as soon as it hits an obstacle, like a real sensor would.
