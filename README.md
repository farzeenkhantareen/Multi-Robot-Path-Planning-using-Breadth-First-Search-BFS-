# 🤖 Multi-Robot Path Planning using Breadth-First Search (BFS)

> A Python implementation of multi-robot path planning using **Breadth-First Search (BFS)** with **time-based collision avoidance** and **checkpoint navigation**.

---

## 📌 Overview

This project demonstrates how multiple robots can safely navigate a 2D grid while:

* 🎯 Visiting required checkpoints
* 🚧 Avoiding collisions with other robots
* ⚡ Staying within an energy limit
* 🏁 Reaching their assigned goal positions

The planner uses a **priority-based planning strategy**, where higher-priority robots reserve grid cells over time, allowing lower-priority robots to plan collision-free paths.

---

## ✨ Features

* 🤖 Multi-robot path planning
* 🔍 Breadth-First Search (BFS)
* ⏱️ Time-aware state representation
* 🚦 Reservation table for collision avoidance
* 📍 Checkpoint support
* ⏸️ Wait action for conflict resolution
* ⚡ Energy constraint handling

---

## 🧠 State Representation

Each search state is represented as:

```text
(x, y, checkpoint_index, time)
```

| Field              | Description                             |
| ------------------ | --------------------------------------- |
| `x, y`             | Current robot position                  |
| `checkpoint_index` | Next checkpoint to visit                |
| `time`             | Current timestep for collision checking |

---

## 🔍 Search Algorithm

The project uses **Breadth-First Search (BFS)** because:

* Every move has the same cost.
* Every wait action also costs one unit.
* BFS guarantees the shortest valid path.
* It naturally finds the minimum-time solution while satisfying all constraints.

---

## 🚦 Collision Avoidance

Robots are planned **one at a time**.

After a robot's path is found, every occupied cell is reserved for its corresponding time step. Remaining robots must avoid these reserved positions, ensuring that no two robots occupy the same location simultaneously.

---

## 📂 Project Structure

```text
📦 Multi-Robot-Path-Planning
├── main.py
├── README.md
├── report.pdf
└── test_cases/
```

---

## 🛠️ Technologies Used

* Python
* Breadth-First Search (BFS)
* Queue
* Object-Oriented Programming

---

## 🚀 Getting Started

Clone the repository:

```bash
git clone https://github.com/your-username/Multi-Robot-Path-Planning.git
```

Navigate to the project directory:

```bash
cd Multi-Robot-Path-Planning
```

Run the program:

```bash
python main.py
```

---

## 📖 Concepts Covered

* Artificial Intelligence
* State Space Search
* Breadth-First Search
* Multi-Agent Systems
* Path Planning
* Collision Detection
* Graph Search

---

## 👨‍💻 Author

**Muhammad Farzeen Khan Tareen**

Computer Science Student
