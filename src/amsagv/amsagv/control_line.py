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

from math import atan2, cos, hypot, isfinite, isnan, radians, sin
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
from amsagv.world import EDGES, MTAG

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
# V_REF = 0.14             # Prejšnja referenčna hitrost [m/s]
V_REF = 0.10               # Konstantna hitrost sledenja črti [m/s]
V_MIN = 0.04               # Najmanjša hitrost v ostrih ovinkih [m/s]
# K_TURN = 1.2            # Koliko zmanjša hitrost pri večjem |w| (da ga ne vrže s črte)
W_MAX = 2.0                # Največja kotna hitrost krmiljenja [rad/s]

OFFSET_LEFT = 0.45        # Kalibriran offset levega roba črte
OFFSET_RIGHT = -0.40     # Kalibriran offset desnega roba črte

# =============================================================================
# PARAMETRI ZA VOŽNJO ČEZ OBMOČJE BREZ ČRTE PROTI LIJAKU (Kalman /estimate)
# =============================================================================
D = 0.1207                 # Medosna razdalja [m]
V_GAP = 0.07               # Počasnejša, varna hitrost čez območje brez črte [m/s]
K_GAP = 2.0                # Ojačevalnik usmerjanja proti lijaku
W_GAP_MAX = 1.5            # Največja kotna hitrost na območju brez črte [rad/s]
GAP_MIN_DIST = 0.65        # Najmanjša prevožena pot čez luknjo, preden spet iščemo črto [m]
GAP_LOOKAHEAD = 0.10       # Razdalja do vodilne točke na načrtovani poti [m]
GAP_CAPTURE_RADIUS = 0.10  # Največji odmik od sredine lijaka za preklop [m]
GAP_CAPTURE_HEADING = 0.8  # Največja napaka smeri sprednje osi pri preklopu [rad]
GAP_LINE_TOLERANCE = 0.20  # Napaka roba, pri kateri ponovno uporabimo polno hitrost
FUNNEL_EXIT_LOOKAHEAD = 0.05  # Krajša vodilna razdalja za oster izhodni zavoj [m]
FUNNEL_EXIT_HEADING = 0.55    # Največja napaka smeri na izhodni ravnini [rad]
ESTIMATE_TIMEOUT = 0.5     # Največja starost ocene /estimate [s]

# Dva odseka na zemljevidu brez črte (začetni virtualni tag -> ciljni lijak):
#   132 -> 143 (lijak desno proti 105)
#   137 -> 142 (lijak levo proti 105)
NO_LINE_GAPS = {132: '39-41', 137: '40-41'}
FUNNEL_CENTER_ID = 105
FUNNEL_OPENING = tuple(
    (EDGES[NO_LINE_GAPS[132]][0][i] + EDGES[NO_LINE_GAPS[137]][0][i]) / 2.0
    for i in (3, 4)
)
# Dejanski lok 105 -> 102 na zemljevidu. Po njem vozimo z EKF, dokler
# sprednja os ni usmerjena vzdolž vodoravne izhodne črte.
_, arc_x, arc_y, arc_r, arc_start, arc_delta = EDGES['41-5'][0]
FUNNEL_ARC = tuple(
    (arc_x + arc_r * cos(radians(arc_start + arc_delta * i / 6)),
     arc_y + arc_r * sin(radians(arc_start + arc_delta * i / 6)))
    for i in range(7)
)
FUNNEL_EXIT_POINT = FUNNEL_ARC[-1]
FUNNEL_EXIT_PATH = (FUNNEL_OPENING, *FUNNEL_ARC, tag_poses[102][:2],
                    (tag_poses[102][0] + 0.07, tag_poses[102][1]))
PHYSICAL_TAGS = set(MTAG.values())


def get_next_node(start_id, action_name):
    """Vrne ID ciljnega vozlišča za dano začetno vozlišče in smer iz tag_map."""
    pos = {'left': 0, 'right': 2, 'straight': 4}.get(action_name)
    links = tag_map.get(start_id, ())
    if pos is None or pos >= len(links) or not links[pos]:
        return None
    return links[pos]


def gap_lookahead_target(start_id, xf, yf):
    """Vodilna točka na poti od začetka praznine do sredine lijaka."""
    _, sx, sy, _, _ = EDGES[NO_LINE_GAPS[start_id]][0]
    ex, ey = FUNNEL_OPENING
    fx, fy = tag_poses[FUNNEL_CENTER_ID][:2]
    length = hypot(ex - sx, ey - sy)
    ux, uy = (ex - sx) / length, (ey - sy) / length
    progress = max(0.0, min(length, (xf - sx) * ux + (yf - sy) * uy))
    remaining = length - progress
    if remaining >= GAP_LOOKAHEAD:
        return sx + (progress + GAP_LOOKAHEAD) * ux, sy + (progress + GAP_LOOKAHEAD) * uy

    # Od odprtine naprej vozimo po sredini lijaka.
    funnel_length = hypot(fx - ex, fy - ey)
    ux, uy = (fx - ex) / funnel_length, (fy - ey) / funnel_length
    funnel_progress = max(0.0, (xf - ex) * ux + (yf - ey) * uy) if progress == length else 0.0
    target_distance = min(funnel_length, funnel_progress + GAP_LOOKAHEAD - remaining)
    return ex + target_distance * ux, ey + target_distance * uy


def funnel_exit_target(xf, yf):
    """Projekcija sprednje osi na izhodni lok in vodilna točka pred njo."""
    segments = []
    progress = 0.0
    best_distance = float('inf')
    total = 0.0
    for (sx, sy), (ex, ey) in zip(FUNNEL_EXIT_PATH, FUNNEL_EXIT_PATH[1:]):
        length = hypot(ex - sx, ey - sy)
        ux, uy = (ex - sx) / length, (ey - sy) / length
        along = max(0.0, min(length, (xf - sx) * ux + (yf - sy) * uy))
        distance = hypot(xf - sx - along * ux, yf - sy - along * uy)
        if distance < best_distance:
            best_distance = distance
            progress = total + along
        segments.append((sx, sy, ux, uy, total, length))
        total += length

    target_distance = min(total, progress + FUNNEL_EXIT_LOOKAHEAD)
    for sx, sy, ux, uy, start, length in segments:
        if target_distance <= start + length:
            along = target_distance - start
            return sx + along * ux, sy + along * uy, progress, total
    tx, ty = FUNNEL_EXIT_PATH[-1]
    return tx, ty, progress, total


def main():
    # Stanje regulatorja črte
    side = DEFAULT_SIDE
    prev_edge = None
    prev_time = None
    reacquiring_line = False
    funnel_exit_active = False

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
        nonlocal route_active, prev_edge, prev_time, reacquiring_line, funnel_exit_active
        route_active = False
        prev_edge = None
        prev_time = None
        reacquiring_line = False
        funnel_exit_active = False
        send_cmd(0.0, 0.0)
        if reason:
            print(f'USTAVITEV: {reason}')

    def set_side(new_side):
        nonlocal side, prev_edge
        if new_side in ('left', 'right', 'straight') and new_side != side:
            side = new_side
            prev_edge = None
            print(f'Smer sledenja: {side}')

    def start_funnel_exit():
        nonlocal funnel_exit_active, prev_edge, prev_time, seg_start_dist
        funnel_exit_active = True
        prev_edge = None
        prev_time = None
        # Črto lahko zaznamo že nekaj cm pred vozliščem 105. Upoštevamo še
        # preostanek poti do vozlišča, da ne preklopimo prezgodaj na naslednji odsek.
        if (last_dist is not None and estimate is not None and estimate_time is not None
                and monotonic() - estimate_time <= ESTIMATE_TIMEOUT):
            x, y, phi = estimate
            xf, yf = x + D * cos(phi), y + D * sin(phi)
            gx, gy = tag_poses[FUNNEL_CENTER_ID][:2]
            if hypot(gx - xf, gy - yf) <= GAP_CAPTURE_RADIUS:
                seg_start_dist = last_dist + max(0.0, gy - yf)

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
        nonlocal reacquiring_line, funnel_exit_active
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
        reacquiring_line = False
        funnel_exit_active = False
        set_side(actions[0][0])
        if USE_KALMAN_GAP and actions[0][1] == FUNNEL_CENTER_ID:
            start_funnel_exit()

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
                gx, gy = tag_poses[goal_id][:2]
                cx, cy = tag_poses[FUNNEL_CENTER_ID][:2]
                if traveled > length + hypot(cx - gx, cy - gy) + 0.20:
                    stop_robot('presežena razdalja brez zaznave črte v lijaku')
                return

            if funnel_exit_active:
                if traveled > length + 0.20:
                    stop_robot('izhodna črta lijaka ni zaznana')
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
        nonlocal action_idx, seg_start_dist
        name, start_id, goal_id, length = actions[action_idx]
        traveled = 0.0 if (last_dist is None or seg_start_dist is None) else (last_dist - seg_start_dist)

        # Brez sveže lege ne moremo določiti, ali smo pri pravem lijaku.
        if estimate is None or estimate_time is None or (now - estimate_time) > ESTIMATE_TIMEOUT:
            return 0.0, 0.0

        x, y, phi = estimate
        gamma = msg.line.heading
        if not isfinite(gamma):
            return 0.0, 0.0
        xf = x + D * cos(phi)
        yf = y + D * sin(phi)

        # Cilj je sredina lijaka, kjer se združita oba poševna robova.
        gx, gy = tag_poses[FUNNEL_CENTER_ID][:2]
        ox, oy = FUNNEL_OPENING
        funnel_heading = atan2(gy - oy, gx - ox)
        heading_error = wrap_to_pi(funnel_heading - (phi + gamma))
        near_funnel = hypot(gx - xf, gy - yf) <= GAP_CAPTURE_RADIUS
        # Odsek 142/143 -> 105 opravimo skupaj z vožnjo do sredine lijaka.
        next_idx = action_idx + 1
        if next_idx < len(actions) and actions[next_idx][2] == FUNNEL_CENTER_ID:
            next_idx += 1
        line_visible = isfinite(msg.line.left) or isfinite(msg.line.right)

        if (traveled >= GAP_MIN_DIST and near_funnel
                and abs(heading_error) <= GAP_CAPTURE_HEADING and line_visible):
            print(f'Črta zaznana v sredini lijaka pri vozlišču {FUNNEL_CENTER_ID}.')
            seg_start_dist = last_dist
            if next_idx >= len(actions):
                stop_robot(f'cilj {route_goal} dosežen v lijaku')
                return 0.0, 0.0
            action_idx = next_idx
            next_name = actions[action_idx][0]
            set_side(next_name)
            start_funnel_exit()
            return None

        # Bližnja vodilna točka zadržuje robota na načrtovani poti.
        tx, ty = gap_lookahead_target(start_id, xf, yf)
        target_angle = atan2(ty - yf, tx - xf)
        alpha = wrap_to_pi(target_angle - (phi + gamma))

        w = max(-W_GAP_MAX, min(W_GAP_MAX, K_GAP * alpha))
        v = V_GAP * max(0.0, cos(alpha))
        return v, w

    def drive_funnel_exit(msg, now):
        nonlocal funnel_exit_active, reacquiring_line, seg_start_dist, prev_edge, prev_time
        if estimate is None or estimate_time is None or now - estimate_time > ESTIMATE_TIMEOUT:
            return 0.0, 0.0
        x, y, phi = estimate
        gamma = msg.line.heading
        if not isfinite(gamma):
            return 0.0, 0.0
        xf, yf = x + D * cos(phi), y + D * sin(phi)
        heading = wrap_to_pi(phi + gamma)
        tx, ty, progress, total = funnel_exit_target(xf, yf)
        ex, ey = FUNNEL_EXIT_POINT

        # Vodoravno izhodno črto iščemo šele po zavoju v desno.
        if (xf >= ex - 0.015 and abs(yf - ey) <= 0.055
                and abs(heading) <= FUNNEL_EXIT_HEADING
                and (isfinite(msg.line.left) or isfinite(msg.line.right))):
            funnel_exit_active = False
            reacquiring_line = True
            prev_edge = None
            prev_time = None
            gx, gy = tag_poses[FUNNEL_CENTER_ID][:2]
            ox, oy = FUNNEL_OPENING
            if last_dist is not None:
                seg_start_dist = last_dist - max(0.0, progress - hypot(gx - ox, gy - oy))
            print('Izhodna črta lijaka dosežena po zavoju desno.')
            return None

        if progress >= total - 0.01:
            stop_robot('izhodna črta lijaka ni zaznana')
            return 0.0, 0.0
        alpha = wrap_to_pi(atan2(ty - yf, tx - xf) - heading)
        w = max(-W_GAP_MAX, min(W_GAP_MAX, K_GAP * alpha))
        return V_MIN * max(0.0, cos(alpha)), w

    # -------------------------------------------------------------------------
    # GLAVNA ZANKA SENZORJA ČRTE (/line)
    # -------------------------------------------------------------------------
    def handle_line(msg):
        nonlocal prev_edge, prev_time, last_dist, reacquiring_line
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
                command = drive_gap_to_funnel(msg, now)
                if command is not None:
                    send_cmd(*command)
                    return
            if funnel_exit_active:
                command = drive_funnel_exit(msg, now)
                if command is not None:
                    send_cmd(*command)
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

        # V lijaku je lahko najprej viden le drugi rob. Po njem se približamo
        # sredini črte, nato se z običajno hitrostjo vrnemo na zahtevani rob.
        if reacquiring_line:
            requested_edge_visible = -1.0 < edge < 1.0
            if side == 'left' and not requested_edge_visible and -1.0 < right < 1.0:
                edge, offset = right, OFFSET_RIGHT
            elif side == 'right' and not requested_edge_visible and -1.0 < left < 1.0:
                edge, offset = left, OFFSET_LEFT
            if requested_edge_visible and abs(edge - offset) <= GAP_LINE_TOLERANCE:
                reacquiring_line = False
                print(f'Črta ponovno zajeta, sledenje {side}.')
            prev_edge = None
            prev_time = None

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
        # v = max(V_MIN, V_REF / (1.0 + K_TURN * abs(w)))
        v = V_GAP if reacquiring_line else V_REF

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
