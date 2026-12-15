"""Full-map shortest paths, virtual tags and unmarked tricycle sections."""

import heapq
import math

import numpy as np
import pytest

from amsagv.graph_gen import tag_map, tag_dets
from amsagv.navigation import FrontPathFollower, RouteProgress
from amsagv.planning import Planning
from amsagv.world import MTAG


def dijkstra(start):
    best = {start: 0.0}
    queue = [(0.0, start)]
    while queue:
        cost, node = heapq.heappop(queue)
        if cost > best[node]:
            continue
        links = tag_map[node]
        for i in range(0, len(links), 2):
            next_, length = links[i:i + 2]
            new = cost + length
            if next_ and new < best.get(next_, math.inf):
                best[next_] = new
                heapq.heappush(queue, (new, next_))
    return best


def test_shortest_paths_for_every_start_goal_on_complete_map():
    planner = Planning()
    for start in tag_map:
        expected = dijkstra(start)
        for goal in tag_map:
            path = planner.find_path(start, goal)
            assert path and path[0] == start and path[-1] == goal
            actions = planner.generate_actions(path)
            assert sum(a[2] for a in actions) == pytest.approx(expected[goal])
            route = RouteProgress(MTAG.values())
            if start != goal:
                assert route.load(actions, 0.0)
                assert route.goal == goal


def test_virtual_tags_advance_by_distance_without_rfid():
    planner = Planning()
    route = RouteProgress(MTAG.values())
    assert route.load(planner.generate_actions([5, 106, 109, 116, 110, 1]), 10.0)
    route.observe_tag(5, 10.0)
    route.advance(10.316)
    assert route.current.start == 106 and route.current.name == 'straight'
    route.advance(10.479)
    assert route.current.start == 109 and route.current.name == 'left'
    route.advance(11.0)
    assert route.active
    route.observe_tag(1, 11.0)
    assert not route.active and route.status == 'reached'


def test_missed_physical_goal_stops_instead_of_driving_forever():
    route = RouteProgress(MTAG.values())
    route.load(Planning().generate_actions([2, 3]), 0.0)
    route.advance(0.218)
    assert route.active
    route.advance(0.4)
    assert not route.active and route.status == 'missed_tag'


def test_counter_reset_cancels_route():
    route = RouteProgress(MTAG.values())
    route.load(Planning().generate_actions([2, 3]), 40.0)
    route.advance(0.0)
    assert not route.active and route.status == 'distance_reset'


@pytest.mark.parametrize('start,goal', [(132, 143), (137, 142)])
def test_unmarked_sections_complete_in_independent_tricycle_model(start, goal):
    from amsagv.graph import Graph
    points = Graph().get_path([start, goal])[:2].T
    follower = FrontPathFollower(points)
    yaw = math.atan2(*(points[1] - points[0])[::-1])
    x = points[0, 0] - follower.wheelbase * math.cos(yaw)
    y = points[0, 1] - follower.wheelbase * math.sin(yaw)
    gamma = 0.0
    for _ in range(6000):
        v, w = follower.update(x, y, yaw, gamma)
        if follower.done:
            break
        assert 0.0 <= v <= 0.04
        assert abs(w) <= 1.5
        body_w = v * math.sin(gamma) / follower.wheelbase
        x += 0.02 * v * math.cos(gamma) * math.cos(yaw)
        y += 0.02 * v * math.cos(gamma) * math.sin(yaw)
        yaw += 0.02 * body_w
        gamma += 0.02 * (w - body_w)
    assert follower.done
    front = [x + follower.wheelbase * math.cos(yaw), y + follower.wheelbase * math.sin(yaw)]
    assert np.linalg.norm(np.array(front) - points[-1]) < 0.02
