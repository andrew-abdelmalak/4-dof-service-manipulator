"""Quality of "Ask the paper": the top three passages must hold the answer."""

import json
import re
from pathlib import Path

import pytest
from build_search_index import Embedder, embed_text, load_vectors, rank

REPO = Path(__file__).resolve().parents[1]

pytest.importorskip("onnxruntime")

# (question, expected PDF pages, regex a passage answering it matches, case-insensitive)
QUESTIONS = [
    ("What servos actuate the manipulator?", {1, 2}, r"MG996R.*SG90|three MG996R"),
    ("What material is the robotic arm made from?", {1, 5}, r"\bPLA\b"),
    (
        "What prior coffee-making robots did the literature review discuss?",
        {1},
        r"Setiawan|Michalkov|Nurba|Salman|Waluyo",
    ),
    (
        "How does the gripper hold a teaspoon without a tool changer?",
        {2},
        r"teaspoon|parallel gripper",
    ),
    ("What baud rate and handshake does the Arduino serial link use?", {2}, r"115,?200|READY"),
    ("Which Arduino pins are connected to each joint?", {2}, r"Base \(J1\): 3|pin assignments"),
    (
        "What are the Denavit-Hartenberg parameters of the four links?",
        {3},
        r"0\.04355.*0\.140|denavit.hartenberg parameters",
    ),
    ("What is the end-effector height when all joint angles are zero?", {3, 4}, r"0\.42555"),
    (
        "How does the inverse kinematics solver handle singularities?",
        {3, 4},
        r"Damped Least-Squares|damping factor|0\.01",
    ),
    ("How accurate is the analytical Jacobian compared to finite differences?", {3, 6}, r"10-?9"),
    (
        "What sampling time and durations are used for the square and circular trajectories?",
        {3, 4},
        r"0\.1\s?s",
    ),
    (
        "How does Gazebo report the end-effector pose during simulation?",
        {4},
        r"/gazebo/get_link_state|30\s?Hz|ee_pose_from_gazebo",
    ),
    (
        "What position error does cold-start inverse kinematics achieve in Python and Octave?",
        {4},
        r"5\.66|4\.96",
    ),
    ("How is the robot base prevented from tipping during fast moves?", {5}, r"wooden board"),
    (
        "What are the five phases of the tea-preparation task?",
        {5, 6},
        r"Sugar Transport|Spoon Approach|Linear Centering",
    ),
    (
        "What are the main limitations of the manipulator and planned future work?",
        {6},
        r"open-loop|backlash|orientation unconstrained|closed-loop",
    ),
    (
        "Why does the arm wobble slightly at square corners?",
        {5, 6},
        r"backlash|deflection|chatter",
    ),
    (
        "Why is the sixth servo kept stationary?",
        {2, 5},
        r"dummy pivot|fixed servo|stationary",
    ),
]
MIN_HIT_RATE = 0.75


@pytest.fixture(scope="module")
def setup():
    index = json.loads((REPO / "site" / "search-index.json").read_text(encoding="utf-8"))
    return index, load_vectors(index), Embedder()


def test_index_shape(setup):
    index, vectors, _ = setup
    assert vectors.shape == (len(index["passages"]), 384)
    assert {p["doc"] for p in index["passages"]} == {"4DOF_Service_Manipulator.pdf"}


def test_index_matches_the_model(setup):
    """A stale or hand-edited index fails: stored vectors must match fresh embeddings."""
    index, vectors, embed = setup
    for i in (0, len(index["passages"]) // 2, len(index["passages"]) - 1):
        p = index["passages"][i]
        fresh = embed([embed_text(p)])[0]
        assert float(fresh @ vectors[i]) > 0.97, p["doc"]


def test_hit_at_3(setup):
    index, vectors, embed = setup
    items = index["passages"]
    queries = embed([q for q, _, _ in QUESTIONS])
    misses = []
    for (question, pages, needle), query in zip(QUESTIONS, queries, strict=True):
        top = [items[i] for i in rank(question, query, items, vectors)[:3]]
        hit = any(p["page"] in pages and re.search(needle, p["text"], re.IGNORECASE) for p in top)
        if not hit:
            misses.append(question)
    rate = 1 - len(misses) / len(QUESTIONS)
    print(f"hit@3 = {rate:.2f} ({len(QUESTIONS) - len(misses)}/{len(QUESTIONS)}); missed: {misses}")
    assert rate >= MIN_HIT_RATE, misses
