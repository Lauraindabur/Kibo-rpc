#!/usr/bin/python3
# -*- coding:utf-8 -*-
import json
import math
import time
import rospy
import threading
import actionlib
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from geometry_msgs.msg import WrenchStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from ib2_msgs.msg import Navigation

# Optional IF examples. Uncomment only what your program uses.
# from std_msgs.msg import Time
# from platform_msgs.msg import UserNodeStatus
# from sensor_msgs.msg import Image


class UserTemplate:

    # Parametros del vuelo con /ctl/wrench 
    MASA = 4.5          # kg
    INERCIA = 0.015     # kg*m^2
    FUERZA_MAX = 0.12   # el sistema no da mas que esto
    TORQUE_MAX = 0.003  
    V_MAX = 0.2         # m/s, velocidad maxima de avance
    W_MAX = 0.3         # rad/s, velocidad maxima de giro
    A_FRENADO = 0.015   # m/s^2, con cuanta aceleracion se planea frenar
    KP_POS = 0.8        # velocidad deseada = KP_POS * error de distancia
    KD_VEL = 2.0        # que tan fuerte corrige la velocidad al avanzar
    KP = 0.8            # velocidad de giro deseada = KP * error de angulo
    KD = 2.0            # que tan fuerte corrige la velocidad de giro

    def __init__(self):
        rospy.init_node('krpc_user')

        # Action client
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        # Service client
        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        # Subscriber de inicio
        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)  # DO NOT REMOVE THIS LINE

        # Subscriber de navegacion
        self.__nav_lock = threading.Lock()
        self.__latest_nav = None
        self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)

        # Optional subscriber example: imagen de la camara principal
        # self.__subscriber_camera = rospy.Subscriber('/camera_main/image_raw', Image, self.__callback_camera_image)

        # Service server
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)  # DO NOT REMOVE THIS LINE

        # Publisher de fuerza y torque
        self.__wrench_pub = rospy.Publisher('/ctl/wrench', WrenchStamped, queue_size=1)

        self.__started = False

        rospy.set_param('/ib2_user/ready', True)  # DO NOT REMOVE THIS LINE

    def __notify_mission_start(self):
        rospy.wait_for_service('/event/mission_start')
        return self.__mission_start().success

    def __notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished')
        return self.__mission_finished().success

    def __notify_checkpoint_passed(self, checkpoint_id):
        # Le avisa al juez que llegamos al checkpoint y espera su respuesta.
        # Devuelve True si el juez lo acepta.
        self.__checkpoint_client.wait_for_server()
        goal = CheckpointPassedGoal()
        goal.checkpoint_id = checkpoint_id
        self.__checkpoint_client.send_goal(goal)
        while not rospy.is_shutdown():
            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.05)):
                return self.__checkpoint_client.get_result().success
        self.__checkpoint_client.cancel_goal()
        return False

    def __run_user_flow(self, msg):
        # Avisa que empieza, ordena los checkpoints y va a cada uno.
        # Cuando llega, le avisa al juez. Al final avisa que termino.
        try:
            if not self.__notify_mission_start():
                return

            # USER EDIT AREA
            intermediate, goal_cp = self.__load_mission_targets()

            nav = self.__get_current_pose_and_vel()
            if nav is None:
                return

            route = self.__sort_route_optimal(
                nav['position'], intermediate, goal_cp, start_quat=nav['quaternion']
            )
            if goal_cp is not None:
                route.append(goal_cp)

            for target in route:
                if rospy.is_shutdown():
                    return

                # el ultimo punto se pide mas preciso y mas quieto
                es_ultimo = target is route[-1]
                llego = self.__fly_to(target, 40.0 if es_ultimo else 30.0, es_ultimo)

                # si no llego bien, lo intenta una vez mas -> si sigue mal, pasa al siguiente
                if not llego and not self.__arrived(target):
                    self.__fly_to(target)
                    self.__wait_for_robot_stop()
                    if not self.__arrived(target):
                        continue

                if not self.__notify_checkpoint_passed(target['checkpoint_id']):
                    self.__wait_for_robot_stop()
                    if not self.__notify_checkpoint_passed(target['checkpoint_id']):
                        return

            if not rospy.is_shutdown():
                self.__notify_mission_finished()

        except Exception as exc:
            rospy.logerr('user flow failed: %s', exc)

    def __callback_start(self, msg):
        # Marca __started = True para no ejecutarse dos veces y llama a __run_user_flow.
        if self.__started:
            return
        self.__started = True
        self.__run_user_flow(msg)

    def __callback_nav(self, data):
        # Guarda el ultimo dato de navegacion que llega.
        with self.__nav_lock:
            self.__latest_nav = data

    def __get_current_pose_and_vel(self):
        # Devuelve la posicion, orientacion y velocidades actuales del robot.
        with self.__nav_lock:
            nav = self.__latest_nav
        if nav is None:
            return None

        p = nav.pose.pose.position
        q = nav.pose.pose.orientation
        v = nav.twist.linear
        w = nav.twist.angular
        return {
            'position': [p.x, p.y, p.z],
            'quaternion': [q.x, q.y, q.z, q.w],
            'linear_speed': math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2),
            'angular_speed': math.sqrt(w.x ** 2 + w.y ** 2 + w.z ** 2)
        }

    # Optional subscriber callback example.
    # def __callback_camera_image(self, data):
    #     rospy.loginfo('camera image: width=%d height=%d encoding=%s',
    #                   data.width, data.height, data.encoding)

    def __send_wrench(self, force, torque, seconds):
        # Publica fuerza y torque 20 veces por segundo.
        msg = WrenchStamped()
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = force
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = torque
        rate = rospy.Rate(20)
        end = rospy.get_time() + seconds
        while rospy.get_time() < end and not rospy.is_shutdown():
            msg.header.stamp = rospy.Time.now()
            self.__wrench_pub.publish(msg)
            rate.sleep()

    def __quat_mult(self, a, b):
        return [a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
                a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
                a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
                a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]]

    def __quat_conj(self, q):
        return [-q[0], -q[1], -q[2], q[3]]

    def __fly_to(self, target, timeout=30.0, estricto=False):
        # Avanza y gira a la vez con /ctl/wrench, corrigiendo con lo que mide
        # Frena a tiempo para no pasarse del punto. Devuelve True si llega
        # (cerca, bien orientado y casi quieto). Con estricto=True pide llegar
        # mas preciso y mas quieto, para que no se mueva mientras se mide
        p_target = target['position']
        q_target = target['quaternion']
        rate = rospy.Rate(20)
        msg = WrenchStamped()
        nav = self.__get_current_pose_and_vel()
        prev_p, prev_q = nav['position'], nav['quaternion']
        prev_t = rospy.get_time()
        start = prev_t
        first_error = self.__distance_3d(prev_p, p_target)
        error = first_error
        angle = 0.0
        v_norm = w_norm = 1.0
        v = [0.0, 0.0, 0.0]
        calm_since = None
        arrived = False
        while not rospy.is_shutdown() and rospy.get_time() - start < timeout:
            rate.sleep()
            nav = self.__get_current_pose_and_vel()
            now = rospy.get_time()
            dt = now - prev_t
            if dt <= 0:
                continue
            p, q = nav['position'], nav['quaternion']

            # velocidad lineal y velocidad angular en el marco del robot
            v = [0.6 * old + 0.4 * (a - b) / dt for old, a, b in zip(v, p, prev_p)]
            d = self.__quat_mult(self.__quat_conj(prev_q), q)
            if d[3] < 0:
                d = [-c for c in d]
            w = [2.0 * c / dt for c in d[:3]]
            prev_p, prev_q, prev_t = p, q, now

            # avance -> fuerza en el marco del ISS y luego en el marco del robot
            e = [t - a for t, a in zip(p_target, p)]
            error = math.sqrt(sum(c * c for c in e))
            if error > first_error * 1.5 + 0.2:
                break
            velocidad = min(self.V_MAX, math.sqrt(2.0 * self.A_FRENADO * error), self.KP_POS * error)
            v_des = [c / error * velocidad for c in e] if error > 1e-6 else [0.0, 0.0, 0.0]
            force = [self.MASA * self.KD_VEL * (a - b) for a, b in zip(v_des, v)]
            f_norm = math.sqrt(sum(c * c for c in force))
            if f_norm > self.FUERZA_MAX:
                force = [c * self.FUERZA_MAX / f_norm for c in force]
            f_robot = self.__quat_mult(self.__quat_mult(self.__quat_conj(q), force + [0.0]), q)[:3]

            # giro -> torque en el marco del robot
            err = self.__quat_mult(self.__quat_conj(q), q_target)
            if err[3] < 0:
                err = [-c for c in err]
            angle = 2.0 * math.acos(min(1.0, err[3]))
            s_half = math.sqrt(err[0] ** 2 + err[1] ** 2 + err[2] ** 2)
            e_rot = [0.0, 0.0, 0.0] if s_half < 1e-9 else [c / s_half * angle for c in err[:3]]
            w_des = [self.KP * c for c in e_rot]
            m = math.sqrt(sum(c * c for c in w_des))
            if m > self.W_MAX:
                w_des = [c * self.W_MAX / m for c in w_des]
            torque = [self.INERCIA * self.KD * (a - b) for a, b in zip(w_des, w)]
            t_norm = math.sqrt(sum(c * c for c in torque))
            if t_norm > self.TORQUE_MAX:
                torque = [c * self.TORQUE_MAX / t_norm for c in torque]

            msg.header.stamp = rospy.Time.now()
            msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = f_robot
            msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = torque
            self.__wrench_pub.publish(msg)

            # llegada -> distancia, angulo, velocidad lineal y velocidad angular
            v_norm = math.sqrt(sum(c * c for c in v))
            w_norm = math.sqrt(sum(c * c for c in w))
            lim_e, lim_a, lim_v, lim_w = (0.03, 0.03, 0.015, 0.015) if estricto else (0.05, 0.07, 0.03, 0.03)
            if error < lim_e and angle < lim_a and v_norm < lim_v and w_norm < lim_w:
                if calm_since is None:
                    calm_since = now
                elif now - calm_since >= (0.5 if estricto else 0.2):
                    arrived = True
                    break
            else:
                calm_since = None

        # si no logra llegar estricto -> vale llegar con el criterio normal
        if estricto and not arrived:
            arrived = error < 0.05 and angle < 0.05 and v_norm < 0.03 and w_norm < 0.03
        self.__send_wrench((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.5)
        return arrived

    def __arrived(self, target):
        # Revisa si el robot quedo a menos de 8 cm y 8 grados del checkpoint
        nav = self.__get_current_pose_and_vel()
        if nav is None:
            return False
        distance = self.__distance_3d(nav['position'], target['position'])
        angle = self.__quaternion_error(nav['quaternion'], target['quaternion'])
        return distance <= 0.08 and angle <= math.radians(8)

    def __stop_processing(self, request):
        try:
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('stop processing failed: %s', exc)
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()

    def __get_checkpoint_id(self, checkpoint):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in checkpoint:
                return int(checkpoint[key])
        return None

    def __parse_checkpoint_target(self, checkpoint):
        # Toma un checkpoint del JSON y deja solo id, posicion y orientacion.
        cp_id = self.__get_checkpoint_id(checkpoint)
        position = checkpoint.get('position')
        if cp_id is None or not (isinstance(position, list) and len(position) >= 3):
            return None

        quaternion = [0.0, 0.0, 0.0, 1.0]
        attitude = checkpoint.get('attitude')
        if isinstance(attitude, dict):
            q = attitude.get('quaternion')
            if isinstance(q, list) and len(q) >= 4:
                quaternion = q

        return {
            'checkpoint_id': cp_id,
            'position': [float(position[0]), float(position[1]), float(position[2])],
            'quaternion': [float(quaternion[0]), float(quaternion[1]), float(quaternion[2]), float(quaternion[3])]
        }

    def __load_mission_targets(self):
        # Pide los checkpoints y los separa en intermedios y meta.
        rospy.wait_for_service('/mission/get_checkpoints', timeout=10.0)
        res = self.__checkpoints()
        if not res.success:
            raise RuntimeError('get_checkpoints failed: {}'.format(res.message))

        payload = json.loads(res.message)
        raw_checkpoints = payload.get('checkpoints', payload.get('Checkpoints', []))
        raw_goal_id = payload.get('goalpoint_id')
        goalpoint_id = int(raw_goal_id) if raw_goal_id is not None else None

        intermediate_checkpoints = []
        goal_checkpoint = None
        for cp in raw_checkpoints:
            if not isinstance(cp, dict):
                continue
            parsed = self.__parse_checkpoint_target(cp)
            if parsed is None:
                continue
            if goalpoint_id is not None and parsed['checkpoint_id'] == goalpoint_id:
                goal_checkpoint = parsed
            else:
                intermediate_checkpoints.append(parsed)

        return intermediate_checkpoints, goal_checkpoint

    def __distance_3d(self, p1, p2):
        dx = p1[0] - p2[0]
        dy = p1[1] - p2[1]
        dz = p1[2] - p2[2]
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    def __quaternion_error(self, q1, q2):
        # Angulo en radianes entre dos orientaciones.
        dot = abs(sum(a * b for a, b in zip(q1, q2)))
        dot = max(-1.0, min(1.0, dot))
        return 2.0 * math.acos(dot)

    def __sort_route_optimal(self, start_pos, checkpoints, goal=None, start_quat=None, w_ang=0.22):
        # Busca con Held-Karp el orden con menor costo: inicio -> intermedios -> meta.
        # El costo de cada tramo es distancia (m) + w_ang * giro (rad).
        n = len(checkpoints)
        if n <= 1:
            return list(checkpoints)

        d = self.__distance_3d
        qe = self.__quaternion_error
        pts = [c['position'] for c in checkpoints]
        qs = [c['quaternion'] for c in checkpoints]
        start_d = [d(start_pos, p) + (w_ang * qe(start_quat, q) if start_quat else 0.0)
                   for p, q in zip(pts, qs)]
        end_d = ([d(p, goal['position']) + w_ang * qe(q, goal['quaternion'])
                  for p, q in zip(pts, qs)] if goal else [0.0] * n)
        dist = [[d(pts[i], pts[j]) + w_ang * qe(qs[i], qs[j]) for j in range(n)]
                for i in range(n)]

        INF = float('inf')
        FULL = 1 << n
        dp = [[INF] * n for _ in range(FULL)]
        parent = [[-1] * n for _ in range(FULL)]

        for j in range(n):
            dp[1 << j][j] = start_d[j]

        for mask in range(1, FULL):
            for last in range(n):
                if not (mask >> last) & 1:
                    continue
                cur = dp[mask][last]
                if cur == INF:
                    continue
                for nxt in range(n):
                    if (mask >> nxt) & 1:
                        continue
                    nm = mask | (1 << nxt)
                    cost = cur + dist[last][nxt]
                    if cost < dp[nm][nxt]:
                        dp[nm][nxt] = cost
                        parent[nm][nxt] = last

        full = FULL - 1
        j = min(range(n), key=lambda k: dp[full][k] + end_d[k])
        order, mask = [], full
        while j != -1:
            order.append(j)
            pj = parent[mask][j]
            mask ^= (1 << j)
            j = pj
        order.reverse()
        return [checkpoints[i] for i in order]

    def __wait_for_robot_stop(self, lin_thr=0.02, ang_thr=0.02, stable_time=0.2, timeout=15.0):
        # Espera a que el robot se quede quieto -> velocidades bajas durante un momento
        start = time.time()
        stable_since = None
        while not rospy.is_shutdown() and time.time() - start < timeout:
            nav = self.__get_current_pose_and_vel()
            if nav is not None and nav['linear_speed'] < lin_thr and nav['angular_speed'] < ang_thr:
                if stable_since is None:
                    stable_since = time.time()
                elif time.time() - stable_since >= stable_time:
                    return True
            else:
                stable_since = None
            rospy.sleep(0.05)
        return False


if __name__ == '__main__':
    UserTemplate().run()
