#!/usr/bin/env python3
"""Navigazione verso target_location (nav2points) — non bloccante.

Il callback ROS non deve restare dentro move_base: altrimenti go_home/DockStation
resta in coda e il robot non torna al dock.
"""

from __future__ import annotations

import json
import math
import os
import threading
from pathlib import Path as FsPath

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, Pose, PoseWithCovarianceStamped, Quaternion
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Path
from std_msgs.msg import Bool, Empty as EmptyMsg, String
from std_srvs.srv import Empty


class GoForwardAvoid:
    def __init__(self):
        self.robot_name = os.getenv("ROBOT_NAME", "robot_alterego3")
        rospy.init_node("navigation", anonymous=False)

        self.path_length = None
        self.global_plan_length = None
        self.is_on_mostra1 = False
        self.publish_true_count = 20

        self._point_list = rospy.get_param("navigation/Locations")
        self._lock = threading.Lock()
        self._pending_target = None  # type: str | None
        self._active_target = None  # type: str | None
        self._cancel = threading.Event()
        self._worker_busy = False

        rospy.on_shutdown(self.shutdown)

        rospy.Subscriber("target_location", String, self.target_location_callback)
        rospy.Subscriber("tour/cancel_nav", EmptyMsg, self._on_cancel_nav)
        rospy.Subscriber("tour/pause", EmptyMsg, self._on_cancel_nav)
        rospy.Subscriber(
            "move_base/TebLocalPlannerROS/local_plan", Path, self.path_callback
        )
        rospy.Subscriber(
            f"/{self.robot_name}/move_base/TebLocalPlannerROS/global_plan",
            Path,
            self.global_plan_callback,
        )
        self.initial_pose_pub = rospy.Publisher(
            "/initialpose", PoseWithCovarianceStamped, queue_size=10
        )
        self.goal_reached_pub = rospy.Publisher("goal_reached", Bool, queue_size=10)

        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("wait for the action server to come up")
        if not self.move_base.wait_for_server(rospy.Duration(30)):
            rospy.logerr("move_base action server not available")
        else:
            rospy.loginfo("move_base ready")

        adriano = FsPath(os.environ.get("ADRIANO_ROOT", "/adriano"))
        self._odom_path = adriano / ".orbstack" / "odom.json"
        self._goal_xy_tol = float(rospy.get_param("~goal_xy_tolerance", 0.6))

        # Worker: processa target in coda senza bloccare i callback ROS
        self._timer = rospy.Timer(rospy.Duration(0.2), self._on_timer)
        rospy.loginfo(
            "[nav2points] ready (non-blocking) — go_home/DockStation preempt OK"
        )

    def _robot_xy(self):
        try:
            d = json.loads(self._odom_path.read_text())
            return float(d["x"]), float(d["y"])
        except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError):
            return None

    def _near_target(self, target, tol=None):
        tol = self._goal_xy_tol if tol is None else tol
        data = self._lookup(target)
        xy = self._robot_xy()
        if not data or not xy:
            return False, None
        tx = float(data["position"]["x"])
        ty = float(data["position"]["y"])
        dist = math.hypot(xy[0] - tx, xy[1] - ty)
        return dist <= tol, dist

    def global_plan_callback(self, msg):
        self.global_plan_length = self.calculate_path_length(msg)

    def path_callback(self, msg):
        self.path_length = self.calculate_path_length(msg)

    def calculate_path_length(self, path):
        length = 0.0
        for i in range(len(path.poses) - 1):
            pose1 = path.poses[i].pose
            pose2 = path.poses[i + 1].pose
            dx = pose1.position.x - pose2.position.x
            dy = pose1.position.y - pose2.position.y
            length += math.sqrt(dx * dx + dy * dy)
        return length

    def _on_cancel_nav(self, _msg=None):
        """Pausa tour / cancel esplicito: ferma move_base e svuota coda target."""
        rospy.logwarn("[nav2points] cancel_nav — stop goals (tour in pausa)")
        with self._lock:
            self._pending_target = None
            self._active_target = None
        self._cancel.set()
        try:
            self.move_base.cancel_all_goals()
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, "cancel goals: %s", exc)

    def target_location_callback(self, msg):
        """Solo accoda il target e preempta il goal corrente — non naviga qui."""
        name = (msg.data or "").strip()
        if not name:
            return
        rospy.loginfo("Target location updated to: %s", name)
        with self._lock:
            same = self._active_target == name and self._pending_target is None
            self._pending_target = name
        if same:
            # già in viaggio lì: non preemptare
            return
        # Preempt così il worker lascia Mostra* e prende DockStation
        self._cancel.set()
        try:
            self.move_base.cancel_all_goals()
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, "cancel goals: %s", exc)

    def _lookup(self, name):
        for location in self._point_list:
            if name in location:
                return location[name]
        return None

    def _on_timer(self, _event):
        if self._worker_busy:
            return
        with self._lock:
            target = self._pending_target
            self._pending_target = None
        if not target:
            return
        self._worker_busy = True
        try:
            self._navigate(target)
        finally:
            self._worker_busy = False

    def _navigate(self, target):
        data = self._lookup(target)
        if data is None:
            rospy.logerr("Unknown target_location: %s", target)
            return

        # NON pubblicare /initialpose verso Mostra1: in MuJoCo odom=pose reale,
        # teletrasportare la stima rompe il ritorno al dock.
        self._active_target = target
        # cancel era settato dal callback che ha accodato QUESTO target → reset
        self._cancel.clear()
        self.goal_reached_pub.publish(False)

        position = data["position"]
        orientation = data["orientation"]
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = position["x"]
        goal.target_pose.pose.position.y = position["y"]
        goal.target_pose.pose.position.z = position["z"]
        goal.target_pose.pose.orientation.x = orientation["x"]
        goal.target_pose.pose.orientation.y = orientation["y"]
        goal.target_pose.pose.orientation.z = orientation["z"]
        goal.target_pose.pose.orientation.w = orientation["w"]

        rospy.loginfo(
            "Navigating to %s (%.2f, %.2f)",
            target,
            position["x"],
            position["y"],
        )

        max_retries = 25
        for attempt in range(max_retries):
            with self._lock:
                newer = self._pending_target
            if rospy.is_shutdown():
                return
            if newer is not None and newer != target:
                rospy.loginfo(
                    "Preempted navigation to %s → pending %s", target, newer
                )
                return
            if self._cancel.is_set() and newer is not None and newer != target:
                rospy.loginfo(
                    "Preempted navigation to %s (new target pending)", target
                )
                return

            try:
                rospy.wait_for_service(
                    f"/{self.robot_name}/move_base/clear_costmaps", timeout=2.0
                )
                rospy.ServiceProxy(
                    f"/{self.robot_name}/move_base/clear_costmaps", Empty
                )()
            except (rospy.ServiceException, rospy.ROSException) as e:
                rospy.logwarn("clear_costmaps: %s", e)

            goal.target_pose.header.stamp = rospy.Time.now()
            self.move_base.send_goal(goal)

            # Aspetta PENDING/ACTIVE: altrimenti get_state() resta SUCCEEDED
            # del goal precedente → "Dock raggiunto" immediato senza muoversi.
            rate = rospy.Rate(10)
            armed = False
            active_since = None
            arm_t0 = rospy.Time.now()
            while not rospy.is_shutdown():
                state = self.move_base.get_state()
                if state in (GoalStatus.PENDING, GoalStatus.ACTIVE):
                    armed = True
                    active_since = rospy.Time.now()
                    break
                if state in (
                    GoalStatus.ABORTED,
                    GoalStatus.REJECTED,
                    GoalStatus.PREEMPTED,
                    GoalStatus.LOST,
                ):
                    break
                if (rospy.Time.now() - arm_t0).to_sec() > 3.0:
                    rospy.logwarn(
                        "move_base non è passato ad ACTIVE (state=%s) — riprovo",
                        state,
                    )
                    break
                rate.sleep()

            min_active_sec = 1.2
            while armed and not rospy.is_shutdown():
                with self._lock:
                    newer = self._pending_target
                if newer is not None and newer != target:
                    self.move_base.cancel_goal()
                    rospy.loginfo("Goal to %s canceled — switching target", target)
                    return
                if self._cancel.is_set() and newer is not None and newer != target:
                    self.move_base.cancel_goal()
                    return
                state = self.move_base.get_state()
                # SUCCEEDED immediato (TF fantasma al dock) → aspetta e verifica pose
                if state == GoalStatus.SUCCEEDED:
                    active_for = (
                        (rospy.Time.now() - active_since).to_sec()
                        if active_since is not None
                        else 0.0
                    )
                    near_now, _ = self._near_target(target)
                    if near_now or active_for >= min_active_sec:
                        break
                    rospy.logwarn_throttle(
                        2.0,
                        "SUCCEEDED troppo presto per %s (active=%.2fs) — attendo",
                        target,
                        active_for,
                    )
                    self.goal_reached_pub.publish(False)
                    rate.sleep()
                    continue
                if state in (
                    GoalStatus.ABORTED,
                    GoalStatus.REJECTED,
                    GoalStatus.PREEMPTED,
                    GoalStatus.LOST,
                ):
                    break
                self.goal_reached_pub.publish(False)
                rate.sleep()

            state = self.move_base.get_state()
            near, dist = self._near_target(target)

            def _publish_reached():
                if target == "Mostra1":
                    self.is_on_mostra1 = True
                elif target == "DockStation":
                    self.is_on_mostra1 = False
                pub_rate = rospy.Rate(10)
                for _ in range(self.publish_true_count):
                    if rospy.is_shutdown() or self._cancel.is_set():
                        break
                    self.goal_reached_pub.publish(True)
                    pub_rate.sleep()

            # Vicino al target: ok anche se move_base ha abortito (oscillazione vicino al goal)
            if near:
                rospy.loginfo(
                    "Goal reached (pose): %s dist=%.2fm state=%s",
                    target,
                    dist if dist is not None else -1.0,
                    state,
                )
                _publish_reached()
                return

            if state == GoalStatus.SUCCEEDED and armed:
                rospy.logwarn(
                    "move_base SUCCEEDED per %s ma robot a %.2fm — ignoro (falso positivo)",
                    target,
                    dist if dist is not None else -1.0,
                )
                state = GoalStatus.ABORTED

            if state == GoalStatus.PREEMPTED or self._cancel.is_set():
                rospy.loginfo("Goal to %s preempted", target)
                return

            status = "ABORTED" if state == GoalStatus.ABORTED else "REJECTED"
            rospy.logwarn(
                "Goal %s (%s, dist=%.2fm). Retry %d/%d",
                status,
                target,
                dist if dist is not None else -1.0,
                attempt + 1,
                max_retries,
            )
            # Falso SUCCEEDED: pausa più lunga così il bridge può allineare TF↔file
            rospy.sleep(2.0 if not near else 1.0)

        rospy.logerr("Failed to reach %s after %d attempts", target, max_retries)
        self.goal_reached_pub.publish(False)

    def shutdown(self):
        rospy.loginfo("Stop")
        self._cancel.set()
        try:
            self.move_base.cancel_all_goals()
        except Exception:
            pass


if __name__ == "__main__":
    try:
        GoForwardAvoid()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Exception thrown")
