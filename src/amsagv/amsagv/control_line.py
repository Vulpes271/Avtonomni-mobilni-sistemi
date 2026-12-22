#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
Vodenje AGV po črti, po načrtovani poti (RFID) in čez območje brez črte (Kalman).

Stikala na vrhu omogočajo hiter prikaz posameznih laboratorijskih vaj:
  - Naloga 2 (samo sledenje črti):
        USE_PATH_PLANNING = False
        USE_KALMAN_GAP    = False
  - Naloga 3 (sledenje poti + RFID značke, brez Kalmana):
        USE_PATH_PLANNING = True
        USE_KALMAN_GAP    = False
  - Naloga 4 (celoten sistem: pot + RFID + Kalman čez območje brez črte proti lijaku):
        USE_PATH_PLANNING = True
        USE_KALMAN_GAP    = True
"""

from math import atan2, cos, hypot, isfinite, isnan, sin
from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from amsagv_msgs.msg import ActionsStamped, LineStamped, TagStamped

from amsagv.ams import (
    Node,
    msg_to_pose,
    qos_actions,
    qos_cmd,
    qos_event,
    qos_sensor,
    wrap_to_pi,
)
from amsagv.graph_gen import tag_map, tag_poses
from amsagv.world import MTAG

# =============================================================================
# STIKALA ZA PRIKAZ POSAMEZNIH NALOG (hitro vklapljanje / zakomentiranje)
# =============================================================================
USE_PATH_PLANNING = True   # False = samo sledenje črti (Naloga 2)
USE_KALMAN_GAP    = True   # True  = čez območje brez črte vodi Kalman proti lijaku (Naloga 4)

# Privzeta stran sledenja, ko je USE_PATH_PLANNING = False
DEFAULT_SIDE = 'left'      # 'left' ali 'right'

# =============================================================================
# PARAMETRI REGULATORJA ZA SLEDENJE ČRTI (PD + upočasnjevanje v ovinkih)
# =============================================================================
KP = 1.6                   # Proporcionalni ojačevalnik
KD = 0.02                  # Diferencialni ojačevalnik
V_REF = 0.14               # Referenčna hitrost na ravnini [m/s]
V_MIN = 0.04               # Najmanjša hitrost v ostrih ovinkih [m/s]
K_TURN = 1.2               # Koliko zmanjša hitrost pri večjem |w| (da ga ne vrže s črte)
W_MAX = 2.0                # Največja kotna hitrost krmiljenja [rad/s]

OFFSET_LEFT = 0.445        # Kalibriran offset levega roba črte
OFFSET_RIGHT = 0.355       # Kalibriran offset desnega roba črte

# =============================================================================
# PARAMETRI ZA VOŽNJO ČEZ OBMOČJE BREZ ČRTE PROTI LIJAKU (Kalman /estimate)
# =============================================================================
D = 0.1207                 # Medosna razdalja [m]
V_GAP = 0.07               # Počasnejša, varna hitrost čez območje brez črte [m/s]
K_GAP = 2.0                # Ojačevalnik usmerjanja proti lijaku
W_GAP_MAX = 1.5            # Največja kotna hitrost na območju brez črte [rad/s]
GAP_MIN_DIST = 0.65        # Najmanjša prevožena pot čez luknjo, preden spet iščemo črto [m]
ESTIMATE_TIMEOUT = 0.5     # Največja starost ocene /estimate [s]

# Dva odseka na zemljevidu brez črte (začetni virtualni tag -> ciljni lijak):
#   132 -> 143 (lijak desno proti 105)
#   137 -> 142 (lijak levo proti 105)
NO_LINE_GAPS = {132, 137}
PHYSICAL_TAGS = set(MTAG.values())


def get_next_node(start_id, action_name):
    """Vrne ID ciljnega vozlišča za dano začetno vozlišče in smer iz tag_map."""
    pos = {'left': 0, 'right': 2, 'straight': 4}.get(action_name)
    links = tag_map.get(start_id, ())
    if pos is None or pos >= len(links) or not links[pos]:
        return None
    return links[pos]


def main():
    # Stanje regulatorja črte
    side = DEFAULT_SIDE
    prev_edge = None
    prev_time = None

    # Stanje načrtovane poti (seznam: (smer, start_id, goal_id, dolzina))
    actions = []
    action_idx = 0
    route_active = not USE_PATH_PLANNING
    route_goal = None
    seg_start_dist = None
    last_dist = None

    # Zadnja ocena lege iz Kalmanovega filtra (/estimate)
    estimate = None
    estimate_time = None

    rclpy.init()
    node = Node('control_line')
    pub_cmd = node.create_publisher(Twist, 'cmd_vel', qos_cmd)

    def send_cmd(v=0.0, w=0.0):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        pub_cmd.publish(msg)

    def stop_robot(reason=''):
        nonlocal route_active, prev_edge, prev_time
        route_active = False
        prev_edge = None
        prev_time = None
        send_cmd(0.0, 0.0)
        if reason:
            print(f'USTAVITEV: {reason}')

    def set_side(new_side):
        nonlocal side, prev_edge
        if new_side in ('left', 'right', 'straight') and new_side != side:
            side = new_side
            prev_edge = None
            print(f'Smer sledenja: {side}')

    # -------------------------------------------------------------------------
    # KALMANOVA OCENA LEGE (/estimate)
    # -------------------------------------------------------------------------
    def handle_estimate(msg):
        nonlocal estimate, estimate_time
        pose = msg_to_pose(msg.pose.pose)
        if all(isfinite(val) for val in pose):
            estimate = pose
            estimate_time = monotonic()

    # -------------------------------------------------------------------------
    # SPREJEM NAČRTOVANE POTI (/path_actions) - Naloga 3 & 4
    # -------------------------------------------------------------------------
    def handle_actions(msg):
        nonlocal actions, action_idx, route_active, route_goal, seg_start_dist, prev_edge
        if not USE_PATH_PLANNING:
            return

        new_actions = []
        for item in msg.actions:
            name = item.action.name
            start_id = item.action.id
            length = item.action.distance
            goal_id = get_next_node(start_id, name)
            if goal_id is None:
                print(f'Neveljavna akcija: {name} iz {start_id}')
                stop_robot('neveljavna pot')
                return
            new_actions.append((name, start_id, goal_id, length))

        if not new_actions:
            stop_robot('prazna pot')
            return

        actions = new_actions
        action_idx = 0
        route_goal = actions[-1][2]
        seg_start_dist = last_dist
        route_active = True
        prev_edge = None
        set_side(actions[0][0])

        print(f'\nNova pot (cilj={route_goal}, korakov={len(actions)}):')
        for name, s, g, length in actions:
            print(f'  {s} -> {g} ({name}, {length:.3f} m)')

    # -------------------------------------------------------------------------
    # SPREJEM RFID ZNAČKE (/tag) - Naloga 3 & 4
    # -------------------------------------------------------------------------
    def handle_tag(msg):
        nonlocal action_idx, seg_start_dist
        if not USE_PATH_PLANNING or not route_active:
            return

        tag = MTAG.get(msg.tag.id)
        if tag is None:
            return

        print(f'RFID tag: {tag}')
        if tag == route_goal:
            stop_robot(f'ciljni tag {tag} dosežen')
            return

        for i in range(action_idx, len(actions)):
            name, start_id, goal_id, length = actions[i]
            if start_id == tag:
                action_idx = i
                seg_start_dist = last_dist
                set_side(name)
                print(f'Akcija: {start_id} -> {goal_id} ({name}, {length:.3f} m)')
                return

    # -------------------------------------------------------------------------
    # NAPREDOVANJE ČEZ VIRTUALNA VOZLIŠČA (brez RFID značke)
    # -------------------------------------------------------------------------
    def advance_virtual_nodes(dist):
        nonlocal action_idx, seg_start_dist
        if not USE_PATH_PLANNING or not route_active or dist is None:
            return
        if seg_start_dist is None:
            seg_start_dist = dist
            return

        while route_active and action_idx < len(actions):
            name, start_id, goal_id, length = actions[action_idx]
            traveled = dist - seg_start_dist

            # Na odseku brez črte preklop naredi zaznava črte v lijaku (spodaj)
            if USE_KALMAN_GAP and start_id in NO_LINE_GAPS:
                if traveled > length + 0.20:
                    stop_robot('presežena razdalja brez zaznave črte v lijaku')
                return

            if traveled < length:
                return

            # Fizični RFID tag ima prednost; če ga zgrešimo za > 0.15 m, se ustavimo
            if goal_id in PHYSICAL_TAGS:
                if traveled > length + 0.15:
                    stop_robot(f'zgrešen fizični tag {goal_id}')
                return

            # Virtualno vozlišče doseženo po razdalji -> naslednja akcija
            seg_start_dist += length
            if action_idx + 1 >= len(actions):
                stop_robot(f'virtualni cilj {goal_id} dosežen')
                return
            action_idx += 1
            next_name, next_start, next_goal, _ = actions[action_idx]
            set_side(next_name)
            print(f'Virtualno vozlišče {next_start} -> {next_goal} ({next_name})')

    # -------------------------------------------------------------------------
    # VOŽNJA ČEZ OBMOČJE BREZ ČRTE PROTI LIJAKU (Naloga 4 - Kalman)
    # -------------------------------------------------------------------------
    def drive_gap_to_funnel(msg, now):
        nonlocal action_idx, seg_start_dist, prev_edge
        name, start_id, goal_id, length = actions[action_idx]
        traveled = 0.0 if (last_dist is None or seg_start_dist is None) else (last_dist - seg_start_dist)

        # POPRAVEK: v lijaku preklopimo šele, ko je viden PRAVI rob za naslednjo akcijo
        # (z leve 137->142->105 je to 'left', z desne 132->143->105 pa 'right').
        # Tako se robot ne ustavi, če bi na skrajnem robu senzorja najprej videl le napačen rob.
        next_side = actions[action_idx + 1][0] if action_idx + 1 < len(actions) else None
        if next_side == 'left':
            target_edge_visible = not isnan(msg.line.left)
        elif next_side == 'right':
            target_edge_visible = not isnan(msg.line.right)
        else:
            target_edge_visible = (not isnan(msg.line.left)) or (not isnan(msg.line.right))

        if traveled >= GAP_MIN_DIST and target_edge_visible:
            print(f'Črta zaznana v lijaku pri vozlišču {goal_id} (rob={next_side})! Preklop na sledenje črti.')
            seg_start_dist = last_dist
            if action_idx + 1 >= len(actions):
                stop_robot(f'cilj {goal_id} dosežen')
                return 0.0, 0.0
            action_idx += 1
            next_name = actions[action_idx][0]
            set_side(next_name)
            prev_edge = None
            return V_MIN, 0.0

        # Preverimo, ali imamo svežo oceno iz Kalmanovega filtra
        if estimate is None or estimate_time is None or (now - estimate_time) > ESTIMATE_TIMEOUT:
            return 0.0, 0.0

        # Ciljna točka: vhod v lijak (goal_id = 142 ali 143), rahlo usmerjeno proti 105
        gx, gy = tag_poses[goal_id][:2]
        if 105 in tag_poses:
            tx = 0.7 * gx + 0.3 * tag_poses[105][0]
            ty = 0.7 * gy + 0.3 * tag_poses[105][1]
        else:
            tx, ty = gx, gy

        x, y, phi = estimate
        gamma = msg.line.heading if isfinite(msg.line.heading) else 0.0

        # Položaj sprednje osi robota
        xf = x + D * cos(phi)
        yf = y + D * sin(phi)

        # Kot proti lijaku in odklon smeri sprednjega kolesa
        target_angle = atan2(ty - yf, tx - xf)
        alpha = wrap_to_pi(target_angle - (phi + gamma))

        w = max(-W_GAP_MAX, min(W_GAP_MAX, K_GAP * alpha))
        v = V_GAP * max(0.25, cos(alpha))
        return v, w

    # -------------------------------------------------------------------------
    # GLAVNA ZANKA SENZORJA ČRTE (/line)
    # -------------------------------------------------------------------------
    def handle_line(msg):
        nonlocal prev_edge, prev_time, last_dist
        now = monotonic()

        if isfinite(msg.line.distance):
            last_dist = msg.line.distance

        if USE_PATH_PLANNING and not route_active:
            send_cmd(0.0, 0.0)
            return

        if USE_PATH_PLANNING:
            advance_virtual_nodes(last_dist)
            if not route_active:
                return

            # Če smo na odseku brez črte (132->143 ali 137->142), prevzame Kalman
            if USE_KALMAN_GAP and actions[action_idx][1] in NO_LINE_GAPS:
                v, w = drive_gap_to_funnel(msg, now)
                send_cmd(v, w)
                return

        # --- Sledenje črti (PD regulator + upočasnjevanje v ovinkih) ---
        left, right = msg.line.left, msg.line.right
        if side == 'left':
            edge, offset = left, OFFSET_LEFT
        elif side == 'right':
            edge, offset = right, OFFSET_RIGHT
        else:
            # 'straight': povprečje obeh robov, če sta vidna
            errs = []
            if not isnan(left):
                errs.append(left - OFFSET_LEFT)
            if not isnan(right):
                errs.append(right - OFFSET_RIGHT)
            edge = sum(errs) / len(errs) if errs else float('nan')
            offset = 0.0

        if isnan(edge):
            prev_edge = None
            prev_time = None
            send_cmd(0.0, 0.0)
            return

        dt = 0.02 if prev_time is None else max(0.005, min(0.1, now - prev_time))
        error = edge - offset
        d_edge = 0.0 if prev_edge is None else (edge - prev_edge) / dt

        w = max(-W_MAX, min(W_MAX, KP * error + KD * d_edge))
        # Upočasnjevanje v ovinkih, da robota pri večji hitrosti ne vrže s črte
        v = max(V_MIN, V_REF / (1.0 + K_TURN * abs(w)))

        prev_edge = edge
        prev_time = now
        send_cmd(v, w)

    # -------------------------------------------------------------------------
    # NAROČNINE NA ROS TEME
    # -------------------------------------------------------------------------
    node.create_subscription(LineStamped, 'line', handle_line, qos_sensor)
    if USE_PATH_PLANNING:
        node.create_subscription(TagStamped, 'tag', handle_tag, qos_event)
        node.create_subscription(ActionsStamped, 'path_actions', handle_actions, qos_actions)
    if USE_KALMAN_GAP:
        node.create_subscription(Odometry, 'estimate', handle_estimate, qos_sensor)

    mode_str = (
        'Naloga 2 (samo sledenje črti)' if not USE_PATH_PLANNING else
        'Naloga 4 (pot + RFID + Kalman čez luknjo)' if USE_KALMAN_GAP else
        'Naloga 3 (pot + RFID, brez Kalmana)'
    )
    print(f'CONTROL LINE zagnan -> {mode_str}')

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            send_cmd(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
