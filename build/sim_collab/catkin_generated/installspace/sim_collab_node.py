#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LEAP ROS PRO —— 子任务 3：仿真系统协同

流程：
  1. 实体机器人在取货停车点停好后，向本节点发送 <就绪信号>
     （话题 /sim_collab/ready，内容为货品名称，例如 "Food"）
  2. 仿真中的 car3 虚拟机器人自动执行：
       导航到物块 -> 机械臂下探 -> 夹爪闭合吸附 -> 抬起 -> 导航到厂区停车点 -> 放置
  3. 放置完成后发布 /sim_collab/done 与 /sim_collab/announce，
     播报文本：“仿真任务已完成，已将<货品名称>放入<仓库类别>”

设计说明：
  * 不依赖 move_base / 地图，直接用 /gazebo/get_model_state + /cmd_vel 闭环，
    因此在没有 gmapping 建图的情况下也能跑通（比赛现场若已建图可直接换成 move_base）。
  * 不改动 spawn_cubes.py（比赛要求该文件不可修改）。
"""

import heapq
import math
import os
import threading

import rospy
from gazebo_msgs.srv import GetLinkState, GetModelState
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# 物块 -> 仓库类别（与 models/cube/meshes 下的贴图一一对应）
CUBE_2_CATEGORY = {
    'cube_0': 'Food',
    'cube_1': 'Daily_Necessities',
    'cube_2': 'Electronics',
}
CATEGORY_2_CUBE = {v: k for k, v in CUBE_2_CATEGORY.items()}
CATEGORY_CN = {
    'Food': '食品区',
    'Daily_Necessities': '日用品区',
    'Electronics': '电子产品区',
}
# 三块地贴厂区（math.world 里 area_* 的中心）与对应的停泊点
WAREHOUSE = {
    'Food':              {'area': (1.00, -2.98), 'park': (1.00, -2.50), 'yaw': -math.pi / 2},
    'Daily_Necessities': {'area': (1.00, -1.50), 'park': (1.00, -1.98), 'yaw':  math.pi / 2},
    'Electronics':       {'area': (2.55, -2.22), 'park': (2.05, -2.22), 'yaw':  0.0},
}

# 由 URDF 做 FK 搜索得到：TCP 落在机器人正前方 0.36 m、离地约 3.6 cm
# 运输姿态必须让 TCP 抬到 0.45 m 以上（[0,1.6,-2.2,-1,0] 会把夹爪收到机身内部，
# 与底盘发生碰撞，实测会导致整车翻倒）
TRAVEL_POSE = [0.0, 0.0, 0.0, 0.0, 0.0]
APPROACH_POSE = [0.0, 2.30, -0.30, -0.30, 1.30]
CARRY_POSE = [0.0, 1.90, -0.25, -0.35, 1.30]
PLACE_POSE = [0.0, 2.35, -0.35, -0.30, 1.30]

GRIPPER_CLOSE = 0.76
GRIPPER_OPEN = 1.50


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class SimCollab(object):
    def __init__(self):
        self.robot = rospy.get_param('~robot_model', 'car3')
        self.pick_standoff = rospy.get_param('~pick_standoff', 0.36)
        self.move_tol = rospy.get_param('~move_tol', 0.02)
        self.max_speed = rospy.get_param('~max_speed', 0.20)
        self.nudge_speed = rospy.get_param('~nudge_speed', 0.03)

        self.get_model = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
        self.get_link = rospy.ServiceProxy('/gazebo/get_link_state', GetLinkState)
        rospy.loginfo('等待 /gazebo/get_model_state ...')
        rospy.wait_for_service('/gazebo/get_model_state', timeout=60)
        rospy.wait_for_service('/gazebo/get_link_state', timeout=60)

        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.arm_pub = rospy.Publisher('/arm_controller/command', JointTrajectory, queue_size=1)
        self.gripper_pub = rospy.Publisher('/gripper_controller/command', Float64, queue_size=1)
        self.done_pub = rospy.Publisher('/sim_collab/done', String, queue_size=5)
        self.announce_pub = rospy.Publisher('/sim_collab/announce', String, queue_size=5)
        self.status_pub = rospy.Publisher('/sim_collab/status', String, queue_size=5)

        self.grasp_ready = False
        self.grasp_state = 'IDLE'
        self.scan = None
        rospy.Subscriber('/scan', LaserScan, self._scan_cb)
        rospy.Subscriber('/grasp_attach/ready', Bool, self._ready_cb)
        rospy.Subscriber('/grasp_attach/state', String, self._state_cb)
        rospy.Subscriber('/sim_collab/ready', String, self._task_cb, queue_size=1)

        self._busy = threading.Event()
        self._load_map()
        rospy.loginfo('sim_collab 就绪：等待 /sim_collab/ready （内容示例：Food / Electronics / Daily_Necessities）')

    # ---------- 回调 ----------
    def _scan_cb(self, msg):
        self.scan = msg

    def _ready_cb(self, msg):
        # Bool 消息，用反序列化后的 data 字段
        try:
            self.grasp_ready = bool(msg.data)
        except AttributeError:
            pass

    def _state_cb(self, msg):
        self.grasp_state = msg.data

    def _task_cb(self, msg):
        if self._busy.is_set():
            rospy.logwarn('上一个协同任务还在执行，忽略本次 ready: %s', msg.data)
            return
        item = self._parse_item(msg.data)
        if item is None:
            rospy.logerr('无法识别的就绪信号: %r', msg.data)
            return
        self._busy.set()
        threading.Thread(target=self._run, args=(item,), daemon=True).start()

    def _parse_item(self, text):
        raw = (text or '').strip()
        if not raw:
            return None
        for cat in CATEGORY_2_CUBE:
            if cat.lower() in raw.lower():
                return cat
        cn = {'食品': 'Food', '日用品': 'Daily_Necessities', '电子': 'Electronics'}
        for k, v in cn.items():
            if k in raw:
                return v
        for cube in CUBE_2_CATEGORY:
            if cube in raw.lower():
                return CUBE_2_CATEGORY[cube]
        return None

    # ---------- 工具 ----------
    def _status(self, text):
        rospy.loginfo('[sim_collab] %s', text)
        self.status_pub.publish(String(data=text))

    def _pose_of(self, name):
        try:
            r = self.get_model(name, 'world')
            if not r.success:
                return None
            p = r.pose.position
            q = r.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
            return (p.x, p.y, p.z, yaw, roll, pitch)
        except rospy.ServiceException:
            return None

    def _upright(self):
        pose = self._pose_of(self.robot)
        if pose is None:
            return True
        roll, pitch = pose[4], pose[5]
        if abs(roll) > 0.35 or abs(pitch) > 0.35:
            self._status('车身倾角过大 (roll=%.2f, pitch=%.2f)，停止运动' % (roll, pitch))
            self._stop()
            return False
        return True

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def _arm(self, positions, secs=2.5):
        traj = JointTrajectory()
        traj.joint_names = ['arm_joint1', 'arm_joint2', 'arm_joint3', 'arm_joint4', 'arm_joint5']
        pt = JointTrajectoryPoint()
        pt.positions = list(positions)
        pt.time_from_start = rospy.Duration(secs)
        traj.points = [pt]
        self.arm_pub.publish(traj)
        rospy.sleep(0.1)

    def _gripper(self, value):
        self.gripper_pub.publish(Float64(data=value))
        rospy.sleep(0.1)

    # ---------- 地图与路径规划 ----------
    def _load_map(self):
        path = rospy.get_param('~map_grid', '')
        if not path:
            try:
                import rospkg
                path = os.path.join(rospkg.RosPack().get_path('sim_collab'), 'config', 'map_grid.txt')
            except Exception:  # noqa: BLE001
                path = ''
        self.grid = None
        if not path or not os.path.isfile(path):
            rospy.logwarn('未找到地图栅格 %s，退化为直线导航', path)
            return
        lines = open(path, encoding='utf-8').read().split('\n')
        m = lines[0].split()
        self.gx0, self.gy0, self.gres = float(m[0]), float(m[1]), float(m[2])
        self.gcols, self.grows = int(m[3]), int(m[4])
        self.grid = lines[1:self.grows + 1]
        rospy.loginfo('地图栅格 %dx%d res=%.2f 载入完成', self.gcols, self.grows, self.gres)

        self.dist = None
        dpath = os.path.join(os.path.dirname(path), 'map_dist.txt')
        if os.path.isfile(dpath):
            dl = open(dpath, encoding='utf-8').read().split('\n')
            m = dl[0].split()
            dcols, drows = int(m[0]), int(m[1])
            self.dist = []
            for line in dl[1:drows + 1]:
                if not line.strip():
                    continue
                self.dist.append([int(v) for v in line.split()])
            if len(self.dist) == self.grows and len(self.dist[0]) == self.gcols:
                rospy.loginfo('净空代价图 %dx%d 载入完成（A* 会贴着走廊中心走）', dcols, drows)
            else:
                rospy.logwarn('净空代价图尺寸不符，忽略')
                self.dist = None

    def _cell(self, x, y):
        return int((x - self.gx0) / self.gres), int((y - self.gy0) / self.gres)

    def _cell_center(self, c):
        return (self.gx0 + (c[0] + 0.5) * self.gres, self.gy0 + (c[1] + 0.5) * self.gres)

    def _free(self, c):
        i, j = c
        return 0 <= i < self.gcols and 0 <= j < self.grows and self.grid[j][i] == '.'

    def _nearest_free(self, c):
        if self._free(c):
            return c
        for r in range(1, 16):
            for di in range(-r, r + 1):
                for dj in range(-r, r + 1):
                    if self._free((c[0] + di, c[1] + dj)):
                        return (c[0] + di, c[1] + dj)
        return None

    def _cell_cost(self, c):
        """离墙越近代价越高，让 A* 尽量走走廊中心。"""
        if not self.dist:
            return 1.0
        i, j = c
        d = self.dist[j][i]
        return 1.0 + 3.0 * max(0.0, (8 - d)) / 8.0

    def _plan(self, start, goal):
        if self.grid is None:
            return None
        s = self._nearest_free(self._cell(*start))
        g = self._nearest_free(self._cell(*goal))
        if s is None or g is None:
            return None
        openq = [(0.0, s)]
        came = {s: None}
        cost = {s: 0.0}
        while openq:
            _, cur = heapq.heappop(openq)
            if cur == g:
                break
            for d in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nb = (cur[0] + d[0], cur[1] + d[1])
                if not self._free(nb):
                    continue
                nc = cost[cur] + math.hypot(d[0], d[1]) * self._cell_cost(nb)
                if nc < cost.get(nb, 1e9):
                    cost[nb] = nc
                    came[nb] = cur
                    heapq.heappush(openq, (nc + math.hypot(nb[0] - g[0], nb[1] - g[1]), nb))
        if g not in came:
            return None
        path, c = [], g
        while c is not None:
            path.append(self._cell_center(c))
            c = came[c]
        return path[::-1]

    def _build_path(self, target):
        pose = self._pose_of(self.robot)
        path = self._plan((pose[0], pose[1]), target) if pose else None
        if not path:
            return [target]
        pts = [path[0]]
        for p in path[1:]:
            if math.hypot(p[0] - pts[-1][0], p[1] - pts[-1][1]) >= 0.12:
                pts.append(p)
        if math.hypot(target[0] - pts[-1][0], target[1] - pts[-1][1]) > 0.01:
            pts.append(target)
        return pts

    def _goto(self, target, yaw, label=''):
        """沿地图栅格 A* 路径行驶：路径贴走廊中心、卡住会重规划。"""
        ok = False
        for attempt in range(5):
            pts = self._build_path(target)
            self._status('%s：规划 %d 个路径点（第 %d 次）' % (label, len(pts), attempt + 1))
            if self._follow(pts, label):
                ok = True
                break
        if not ok:
            self._status('%s：三次尝试仍未到达，继续后续流程' % label)
        self._stop()
        rospy.sleep(0.2)
        self._rotate_to(yaw)

    def _follow(self, pts, label):
        rate = rospy.Rate(10)
        for wp in pts:
            t0 = rospy.Time.now()
            last_pose = None
            last_move = rospy.Time.now()
            while not rospy.is_shutdown():
                pose = self._pose_of(self.robot)
                if pose is None:
                    rate.sleep()
                    continue
                if abs(pose[4]) > 0.35 or abs(pose[5]) > 0.35:
                    self._status('车身倾角过大，停止导航')
                    self._stop()
                    return True
                dx, dy = wp[0] - pose[0], wp[1] - pose[1]
                dist = math.hypot(dx, dy)
                if dist < 0.09:
                    break
                err = wrap(math.atan2(dy, dx) - pose[3])
                if abs(err) > 1.55:
                    # 已经越过该路径点，直接跳过，避免来回摆
                    break
                tw = Twist()
                if abs(err) > 0.7:
                    tw.angular.z = clip(1.6 * err, -0.9, 0.9)
                else:
                    tw.linear.x = clip(0.9 * dist + 0.05, 0.04, self.max_speed)
                    tw.angular.z = clip(1.8 * err, -0.9, 0.9)
                    # 侧向净空过小时把车推离墙面，避免贴墙蹭死
                    left = self._clearance(55, 90)
                    right = self._clearance(-90, -55)
                    if left < 0.16:
                        tw.angular.z -= 0.8 * (0.16 - left)
                    if right < 0.16:
                        tw.angular.z += 0.8 * (0.16 - right)
                    if self._clearance(-12, 12) < 0.18:
                        tw.linear.x = min(tw.linear.x, 0.04)
                self.cmd_pub.publish(tw)

                if last_pose is None:
                    last_pose = pose
                elif math.hypot(pose[0] - last_pose[0], pose[1] - last_pose[1]) > 0.02:
                    last_pose = pose
                    last_move = rospy.Time.now()
                elif (rospy.Time.now() - last_move).to_sec() > 4.0:
                    self._status('%s 卡住，倒车后重规划' % label)
                    back = Twist()
                    back.linear.x = -0.12
                    for _ in range(8):
                        self.cmd_pub.publish(back)
                        rate.sleep()
                    self._stop()
                    return False
                if (rospy.Time.now() - t0).to_sec() > 60.0:
                    rospy.logwarn('%s 到点超时，重新规划', label)
                    return False
                rate.sleep()
        return True

    def _rotate_to(self, yaw):
        """原地转到目标朝向。"""
        rate = rospy.Rate(10)
        t0 = rospy.Time.now()
        while not rospy.is_shutdown():
            pose = self._pose_of(self.robot)
            if pose is None:
                rate.sleep()
                continue
            err = wrap(yaw - pose[3])
            if abs(err) < 0.05:
                break
            tw = Twist()
            tw.angular.z = clip(1.4 * err, -0.7, 0.7)
            self.cmd_pub.publish(tw)
            if (rospy.Time.now() - t0).to_sec() > 15.0:
                break
            rate.sleep()
        self._stop()
        rospy.sleep(0.2)

    def _clearance(self, lo_deg, hi_deg):
        """激光扇区最小距离（度，车体系：0 正前、+ 左、- 右）。"""
        s = self.scan
        if s is None or not s.ranges:
            return 99.0
        lo = math.radians(lo_deg)
        hi = math.radians(hi_deg)
        vals = []
        a = s.angle_min
        inc = s.angle_increment
        for r in s.ranges:
            if lo <= a <= hi and r == r and 0.05 < r < 20:
                vals.append(r)
            a += inc
        return min(vals) if vals else 99.0

    def _drive_to(self, target, yaw, tol=None, timeout=120.0, label='', avoid=True, need_yaw=True):
        tol = self.move_tol if tol is None else tol
        t0 = rospy.Time.now()
        rate = rospy.Rate(10)
        last_pose = None
        last_move_t = rospy.Time.now()
        while not rospy.is_shutdown():
            pose = self._pose_of(self.robot)
            if pose is None:
                rate.sleep()
                continue
            if abs(pose[4]) > 0.35 or abs(pose[5]) > 0.35:
                self._status('车身倾角过大 (roll=%.2f, pitch=%.2f)，停止导航' % (pose[4], pose[5]))
                break
            if last_pose is not None:
                moved = math.hypot(pose[0] - last_pose[0], pose[1] - last_pose[1])
                turned = abs(wrap(pose[3] - last_pose[3]))
                if moved > 0.02 or turned > 0.08:
                    last_pose = pose
                    last_move_t = rospy.Time.now()
                elif (rospy.Time.now() - last_move_t).to_sec() > 3.0:
                    # 卡住：后退 + 掉头
                    self._status('%s 卡住，执行倒车脱困' % label)
                    back = Twist()
                    back.linear.x = -0.15
                    for _ in range(10):
                        self.cmd_pub.publish(back)
                        rate.sleep()
                    self._stop()
                    turn = Twist()
                    turn.angular.z = 0.9
                    for _ in range(12):
                        self.cmd_pub.publish(turn)
                        rate.sleep()
                    self._stop()
                    last_move_t = rospy.Time.now()
                    last_pose = None
                    continue
            else:
                last_pose = pose

            dx, dy = target[0] - pose[0], target[1] - pose[1]
            dist = math.hypot(dx, dy)
            dyaw = wrap(yaw - pose[3])
            if dist < tol and (not need_yaw or abs(dyaw) < 0.08):
                break

            twist = Twist()
            front = self._clearance(-20, 20) if avoid else 99.0
            if front < 0.25:
                # 前方贴墙/锥桶：原地转向空隙更大的一侧
                twist.angular.z = 0.7 if self._clearance(10, 80) >= self._clearance(-80, -10) else -0.7
                self._status('%s 前方 %.2f m 有障碍，绕行' % (label, front))
            elif abs(dyaw) > 0.45:
                twist.angular.z = clip(1.4 * dyaw, -0.7, 0.7)
            else:
                twist.linear.x = clip(0.9 * dist + 0.02, 0.03, self.max_speed)
                twist.angular.z = clip(1.6 * dyaw, -0.7, 0.7)
            self.cmd_pub.publish(twist)
            if (rospy.Time.now() - t0).to_sec() > timeout:
                rospy.logwarn('导航超时 %s，继续后续步骤', label)
                break
            rate.sleep()
        self._stop()
        rospy.sleep(0.3)
        pose = self._pose_of(self.robot)
        if pose:
            rospy.loginfo('%s 到位: (%.3f, %.3f, yaw=%.3f)', label, pose[0], pose[1], pose[3])

    def _link_pose_of(self, link):
        try:
            r = self.get_link(link, 'world')
            if not r.success:
                return None
            p = r.link_state.pose.position
            return (p.x, p.y, p.z)
        except rospy.ServiceException:
            return None

    def _servo_to_cube(self, cube_xy):
        """把物块对齐到 TCP 正下方：以实测 TCP 相对车体的偏移为目标做闭环修正。

        TCP 前伸位置受关节安装误差影响（实测前伸约 0.40 m、横向偏移 8 cm），
        所以不写死距离，直接用 get_link_state 量出来再对齐。
        """
        rate = rospy.Rate(10)
        t0 = rospy.Time.now()
        while not rospy.is_shutdown():
            pose = self._pose_of(self.robot)
            tcp = self._link_pose_of('car3::tcp_link')
            if pose is None or tcp is None:
                rate.sleep()
                continue
            if abs(pose[4]) > 0.35 or abs(pose[5]) > 0.35:
                self._status('对齐时车身倾角过大，停止')
                break
            c, s = math.cos(pose[3]), math.sin(pose[3])
            tx, ty = tcp[0] - pose[0], tcp[1] - pose[1]
            tcp_bx, tcp_by = c * tx + s * ty, -s * tx + c * ty
            gx, gy = cube_xy[0] - pose[0], cube_xy[1] - pose[1]
            cube_bx, cube_by = c * gx + s * gy, -s * gx + c * gy
            ex, ey = cube_bx - tcp_bx, cube_by - tcp_by
            err = math.hypot(ex, ey)
            ang = math.atan2(ey, ex)
            twist = Twist()
            twist.angular.z = clip(1.5 * ang, -0.35, 0.35)
            if abs(ang) < 0.35:
                twist.linear.x = clip(0.9 * err * math.cos(ang), -0.04, 0.10)
            self.cmd_pub.publish(twist)
            if err < 0.008:
                break
            if (rospy.Time.now() - t0).to_sec() > 30:
                rospy.logwarn('对齐超时（残余 %.3f m），继续抓取尝试', err)
                break
            rate.sleep()
        self._stop()
        rospy.sleep(0.3)

    # ---------- 主流程 ----------
    def _run(self, category):
        try:
            cube = CATEGORY_2_CUBE[category]
            house = WAREHOUSE[category]
            self._status('收到就绪信号：%s（%s）' % (category, cube))

            # 先收臂到运输姿态，避免行驶时机身失衡
            self._arm(TRAVEL_POSE, 2.0)
            rospy.sleep(2.2)

            cube_pose = self._pose_of(cube)
            if cube_pose is None:
                self._status('找不到物块模型 %s，请确认 spawn_cubes 已运行' % cube)
                return
            self._status('物块 %s 位于 (%.2f, %.2f)' % (cube, cube_pose[0], cube_pose[1]))

            # 1) 开到取货停车点（用首次视线方向冻结接近方向）
            robot_pose = self._pose_of(self.robot)
            ang = math.atan2(cube_pose[1] - robot_pose[1], cube_pose[0] - robot_pose[0])
            park = (cube_pose[0] - self.pick_standoff * math.cos(ang),
                    cube_pose[1] - self.pick_standoff * math.sin(ang))
            self._status('前往取货点 (%.2f, %.2f)' % park)
            self._goto(park, ang, '取货点')

            # 2) 机械臂下探 + 精细对齐
            self._status('机械臂下探到抓取姿态')
            self._arm(APPROACH_POSE, 2.0)
            rospy.sleep(2.2)
            self._servo_to_cube((cube_pose[0], cube_pose[1]))

            # 3) 微调直到 /grasp_attach/ready 为 True（TCP 进入物块体积）
            self._status('微调对位，等待 /grasp_attach/ready')
            rate = rospy.Rate(10)
            for _ in range(60):
                if self.grasp_ready:
                    break
                t = Twist()
                t.linear.x = self.nudge_speed
                self.cmd_pub.publish(t)
                rate.sleep()
            self._stop()
            rospy.sleep(0.5)
            self._status('ready=%s, distance 状态=%s' % (self.grasp_ready, self.grasp_state))

            # 4) 闭合夹爪
            self._status('闭合夹爪')
            self._gripper(GRIPPER_CLOSE)
            rospy.sleep(1.2)
            if self.grasp_state != 'GRASPING':
                rospy.logwarn('未进入 GRASPING，退回 2cm 再试一次')
                for _ in range(10):
                    t = Twist()
                    t.linear.x = -0.03
                    self.cmd_pub.publish(t)
                    rate.sleep()
                self._stop()
                self._gripper(GRIPPER_CLOSE)
                rospy.sleep(1.2)
            self._status('抓取状态：%s' % self.grasp_state)
            if self.grasp_state != 'GRASPING':
                self._status('抓取失败：夹爪没有吸附到物块，终止本次协同（不误报完成）')
                self.done_pub.publish(String(data='FAIL|%s' % category))
                return

            # 5) 抬起并搬运
            self._status('抬起机械臂，前往%s' % CATEGORY_CN[category])
            self._arm(CARRY_POSE, 2.0)
            rospy.sleep(2.2)
            self._goto(house['park'], house['yaw'], '厂区停车点')

            # 6) 放置
            self._status('机械臂下探放置')
            self._arm(PLACE_POSE, 2.5)
            rospy.sleep(2.6)
            self._status('张开夹爪，放置物块')
            self._gripper(GRIPPER_OPEN)
            rospy.sleep(1.5)

            cube_after = self._pose_of(cube)
            place_err = None
            if cube_after:
                ax, ay = house['area']
                place_err = math.hypot(cube_after[0] - ax, cube_after[1] - ay)
                self._status('放置完成，物块距库位中心 %.3f m' % place_err)
            if place_err is not None and place_err > 0.60:
                self._status('放置位置偏差过大（%.2f m），请检查停车点' % place_err)

            sentence = '仿真任务已完成，已将%s放入%s' % (category, CATEGORY_CN[category])
            self.done_pub.publish(String(data='OK|%s|%s' % (category, CATEGORY_CN[category])))
            self.announce_pub.publish(String(data=sentence))
            self._status(sentence)
        except Exception as exc:  # noqa: BLE001
            rospy.logerr('协同流程异常: %s', exc)
            self._stop()
        finally:
            self._busy.clear()


if __name__ == '__main__':
    rospy.init_node('sim_collab')
    SimCollab()
    rospy.spin()
