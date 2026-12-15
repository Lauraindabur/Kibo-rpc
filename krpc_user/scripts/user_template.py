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
from geometry_msgs.msg import PoseStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType
from ib2_msgs.msg import Navigation

# Optional IF examples. Uncomment only what your program uses.
# from std_msgs.msg import Time
# from platform_msgs.msg import UserNodeStatus
# from sensor_msgs.msg import Image


class UserTemplate:

    def __init__(self):
        rospy.init_node('krpc_user')

        # Action client
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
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

        self.__started = False
        self.__action_active = False

        rospy.set_param('/ib2_user/ready', True)  # DO NOT REMOVE THIS LINE

    def __notify_mission_start(self):
        rospy.wait_for_service('/event/mission_start')
        return self.__mission_start().success

    def __notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished')
        return self.__mission_finished().success

    def __notify_checkpoint_passed(self, checkpoint_id):
        # Le avisa al juez que llegamos al checkpoint y espera su respuesta ->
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

    def __move_to_checkpoint(self, checkpoint_target):
        # Manda el robot al checkpoint con /ctl/command (posicion + orientacion)
        # y espera a que termine -> Si antes de que termine ya esta muy cerca,
        # quieto y bien orientado, cancela el comando para no perder tiempo.
        position = checkpoint_target['position']
        quaternion = checkpoint_target['quaternion']

        target = PoseStamped()
        target.pose.position.x = position[0]
        target.pose.position.y = position[1]
        target.pose.position.z = position[2]
        target.pose.orientation.x = quaternion[0]
        target.pose.orientation.y = quaternion[1]
        target.pose.orientation.z = quaternion[2]
        target.pose.orientation.w = quaternion[3]

        command_type = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)
        goal = CtlCommandGoal(target=target, type=command_type)
        self.__action_active = True
        try:
            self.__command.send_goal(goal)
            in_zone_since = None
            while not rospy.is_shutdown():
                if self.__command.wait_for_result(rospy.Duration(0.05)):
                    result = self.__command.get_result()
                    return result.type == CtlCommandResult.TERMINATE_SUCCESS

                nav = self.__get_current_pose_and_vel()
                if nav is not None:
                    dist = self.__distance_3d(nav['position'], position)
                    ang = self.__quaternion_error(nav['quaternion'], quaternion)
                    if (
                        dist <= 0.06
                        and ang <= math.radians(6.0)
                        and nav['linear_speed'] <= 0.02
                        and nav['angular_speed'] <= 0.02
                    ):
                        if in_zone_since is None:
                            in_zone_since = time.time()
                        elif time.time() - in_zone_since >= 0.15:
                            self.__command.cancel_goal()
                            self.__command.wait_for_result(rospy.Duration(1.0))
                            return True
                    else:
                        in_zone_since = None

            self.__command.cancel_goal()
            return False
        finally:
            self.__action_active = False

    def __arrived(self, target):
        # Revisa si el robot quedo a menos de 8 cm y 8 grados del checkpoint.
        nav = self.__get_current_pose_and_vel()
        if nav is None:
            return False
        distance = self.__distance_3d(nav['position'], target['position'])
        angle = self.__quaternion_error(nav['quaternion'], target['quaternion'])
        return distance <= 0.08 and angle <= math.radians(8)

    def __run_user_flow(self, msg):
        # Aca se avisa que empieza, ordena los checkpoints,
        # va a cada uno (repite el movimiento una vez si no llego bien)
        try:
            if not self.__notify_mission_start():
                return

            # USER EDIT AREA
            intermediate, goal_cp = self.__load_mission_targets()

            nav = self.__get_current_pose_and_vel()
            if nav is None:
                rospy.logwarn('todavia no hay datos de navegacion')
                return

            route = self.__sort_route_optimal(
                nav['position'], intermediate, goal_cp, start_quat=nav['quaternion']
            )
            if goal_cp is not None:
                route.append(goal_cp)

            for target in route:
                if rospy.is_shutdown():
                    return

                if not self.__move_to_checkpoint(target):
                    rospy.logwarn('fallo movimiento al cp %d', target['checkpoint_id'])
                    return
                self.__wait_for_robot_stop()

                if not self.__arrived(target):
                    rospy.logwarn('re-correccion cp %d', target['checkpoint_id'])
                    if not self.__move_to_checkpoint(target):
                        return
                    self.__wait_for_robot_stop()
                    if not self.__arrived(target):
                        rospy.logwarn('el robot no alcanzo el cp %d', target['checkpoint_id'])
                        return

                if not self.__notify_checkpoint_passed(target['checkpoint_id']):
                    rospy.logwarn('fallo validacion del cp %d', target['checkpoint_id'])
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

    def __stop_processing(self, request):
        # Cuando el sistema pide parar, cancela el movimiento en curso y responde.
        try:
            if self.__action_active:
                self.__command.cancel_goal()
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
        # Espera a que el robot se quede quieto (velocidades bajas durante un momento)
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
