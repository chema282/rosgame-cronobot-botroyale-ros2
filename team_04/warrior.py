#!/usr/bin/env python3

import random
import math
import rclpy
import json
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rosgame_msgs.msg import RosgameTwist
from rosgame_bridge.srv import RosgameRegister

TEAM_ID = "team_04"


class WarriorNode(Node):
    # Inicializa variables del robot, sensores, memoria y registro en el juego
    def __init__(self):
        super().__init__(f"{TEAM_ID}_warrior")

        # Estado del robot
        self.health = 100
        self.battery = 100.0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.gamma = 0.0
        self.hammer_enabled = False
        self.shield_enabled = False
        self.speedboost_enabled = False

        # Detecciones del FOV
        self.skill_pos_list = []
        self.charger_pos_list = []
        self.player_pos_list = []

        # Datos del LiDAR
        self.laser_ready = False
        self.laser_ranges = []
        self.laser_angle_min = 0.0
        self.laser_angle_inc = 0.0
        self.laser_range_max = 3.0
        self.min_front = 3.0
        self.min_left = 3.0
        self.min_right = 3.0
        self.avg_left = 3.0
        self.avg_right = 3.0
        self.min_back_sides = 3.0

        # Variables de evasion y anti-atasco
        self.avoiding = False
        self.turn_dir = 1.0
        self.stuck_ticks = 0
        self.stuck_ref_x = None
        self.stuck_ref_y = None
        self.escape_ticks = 0
        self.escape_dir = 1.0

        # Memoria de cargadores y exploracion
        self.known_chargers = []
        self.explore_target = None
        self.explore_ticks = 0

        # Estados y combate
        self.state = "EXPLORE"
        self.recharging = False
        self.danger_pos = None
        self.evade_ticks = 0
        self.last_enemy_pos = None
        self.chase_ticks = 0
        self.last_enemy_weak = False
        self.berserk_hp_threshold = 35
        self.ram_retreat_ticks = 0
        self.status_ticks = 0

        # Conexion con el servicio de registro
        self.cli = self.create_client(RosgameRegister, 'register_service')
        while not self.cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().info('Register service not available, waiting...')

        self.nick = self.get_name()
        self.register_player()

    # Registra al jugador en el bridge para obtener su codigo privado
    def register_player(self):
        req = RosgameRegister.Request()
        req.username = self.nick
        self.code = "-1"
        self.cont = 0

        while self.code == "-1" and rclpy.ok():
            future = self.cli.call_async(req)
            rclpy.spin_until_future_complete(self, future)
            res = future.result()

            if res is not None:
                self.code = res.code
                if self.code == "-1":
                    self.get_logger().warning("Username taken. Retrying with incremented nick...")
                    self.nick = f"{TEAM_ID}_warrior_{self.cont}"
                    req.username = self.nick
                    self.cont += 1
                else:
                    self.init_subscribers_and_publishers()
            else:
                self.get_logger().error("Failed to connect to registration service.")

    # Crea el publicador de velocidad, los suscriptores y el timer de control
    def init_subscribers_and_publishers(self):
        self.pub_cmdvel = self.create_publisher(RosgameTwist, f'/{self.code}/cmd_vel', 1)
        self.sub_laserscan = self.create_subscription(LaserScan, f'/{self.code}/laser_scan', self.process_laser_info, 1)
        self.sub_sceneinfo = self.create_subscription(String, f'/{self.code}/scene_info', self.process_scene_info, 1)
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info(f"== [CyPR] Warrior Node '{self.nick}' registered! ==")

    # Publica la velocidad lineal y angular junto con el codigo del jugador
    def send_velocity(self, linear_x, angular_z):
        msg = RosgameTwist()
        msg.code = self.code
        msg.vel.linear.x = float(linear_x)
        msg.vel.angular.z = float(angular_z)
        self.pub_cmdvel.publish(msg)

    # Limpia las lecturas del LiDAR y calcula distancias minimas y medias por sectores
    def process_laser_info(self, msg):
        self.laser_angle_min = msg.angle_min
        self.laser_angle_inc = msg.angle_increment
        self.laser_range_max = msg.range_max

        clean_ranges = []
        for r in msg.ranges:
            if math.isnan(r) or math.isinf(r) or r < msg.range_min or r > msg.range_max:
                clean_ranges.append(msg.range_max)
            else:
                clean_ranges.append(r)

        self.laser_ranges = clean_ranges

        front_dists = []
        left_dists = []
        right_dists = []
        back_side_dists = []

        front_limit = math.radians(25)
        side_limit = math.radians(90)

        for i in range(len(clean_ranges)):
            dist = clean_ranges[i]
            angle = msg.angle_min + i * msg.angle_increment
            if -front_limit <= angle <= front_limit:
                front_dists.append(dist)
            elif front_limit < angle <= side_limit:
                left_dists.append(dist)
            elif -side_limit <= angle < -front_limit:
                right_dists.append(dist)
            else:
                back_side_dists.append(dist)

        if len(front_dists) > 0:
            self.min_front = min(front_dists)
        else:
            self.min_front = msg.range_max

        if len(left_dists) > 0:
            self.min_left = min(left_dists)
            self.avg_left = sum(left_dists) / len(left_dists)
        else:
            self.min_left = msg.range_max
            self.avg_left = msg.range_max

        if len(right_dists) > 0:
            self.min_right = min(right_dists)
            self.avg_right = sum(right_dists) / len(right_dists)
        else:
            self.min_right = msg.range_max
            self.avg_right = msg.range_max

        if len(back_side_dists) > 0:
            self.min_back_sides = min(back_side_dists)
        else:
            self.min_back_sides = msg.range_max

        self.laser_ready = True

    # Lee el JSON de la escena y actualiza estado, habilidades y objetos del FOV
    def process_scene_info(self, msg):
        try:
            scene_data = json.loads(msg.data)

            self.health = int(scene_data.get("Health", 100))
            self.battery = float(scene_data.get("Battery_Level", 100.0))

            pose = scene_data.get("Robot_Pose", {})
            self.pos_x = float(pose.get("x", 0.0))
            self.pos_y = float(pose.get("y", 0.0))
            self.gamma = float(pose.get("gamma", 0.0))

            skills = scene_data.get("Skills", {})
            self.hammer_enabled = bool(skills.get("Hammer", False))
            self.shield_enabled = bool(skills.get("Shield", False))
            self.speedboost_enabled = bool(skills.get("SpeedBoost", False))

            fov = scene_data.get("FOV", {})
            self.charger_pos_list = fov.get("Chargers_Positions", [])
            self.skill_pos_list = fov.get("Skills_Positions", [])
            self.player_pos_list = fov.get("Players_Positions", [])

            self.update_known_chargers()

        except Exception as e:
            self.get_logger().error(f"[WARRIOR] Error parsing JSON payload: {e}")

    # Calcula la velocidad lineal y angular hacia un objetivo usando vectores de atraccion y repulsion
    def compute_go_to_goal(self, target_x, target_y, v_max=0.85, avoid_obstacles=True):
        dx = target_x - self.pos_x
        dy = target_y - self.pos_y
        angle_to_goal = math.atan2(dy, dx)
        angle_err = self.normalize_angle(angle_to_goal - self.gamma)

        att_x = math.cos(angle_err)
        att_y = math.sin(angle_err)

        rep_x = 0.0
        rep_y = 0.0
        if avoid_obstacles and len(self.laser_ranges) > 0:
            influence_dist = 1.20
            max_angle = math.radians(100)
            count = 0

            for i in range(len(self.laser_ranges)):
                dist = self.laser_ranges[i]
                ray_angle = self.laser_angle_min + i * self.laser_angle_inc
                if -max_angle <= ray_angle <= max_angle and dist < influence_dist:
                    strength = ((influence_dist - dist) / influence_dist) ** 2
                    rep_x -= math.cos(ray_angle) * strength
                    rep_y -= math.sin(ray_angle) * strength
                    count += 1

            if count > 0:
                rep_x /= count
                rep_y /= count

        k_att = 1.0
        k_rep = 2.2
        total_x = k_att * att_x + k_rep * rep_x
        total_y = k_att * att_y + k_rep * rep_y

        desired_angle = math.atan2(total_y, total_x)

        w_max = 1.6
        w = self.clamp(2.0 * desired_angle, -w_max, w_max)

        if abs(desired_angle) > math.radians(65):
            v = 0.0
        else:
            v = v_max * math.cos(desired_angle)
            if avoid_obstacles and self.min_front < 1.40:
                safety_scale = self.clamp((self.min_front - 0.55) / (1.40 - 0.55), 0.15, 1.0)
                v = v * safety_scale

        return v, w

    # Bucle principal de control que decide el estado del robot y envia las velocidades
    def control_loop(self):
        if not self.laser_ready:
            return

        if self.health <= 0:
            self.set_state("DEAD")
            self.send_velocity(0.0, 0.0)
            return

        # Maniobra de escape si se detecto atasco
        if self.escape_ticks > 0:
            self.escape_ticks -= 1
            if self.escape_ticks > 8 and self.min_back_sides > 0.40:
                v = -0.18
            else:
                v = 0.0
            w = 1.4 * self.escape_dir
            self.send_velocity(v, w)
            return

        # Comprobacion periodica de atasco cada 2 segundos
        if self.stuck_ref_x is None or self.ram_retreat_ticks > 0:
            self.stuck_ref_x = self.pos_x
            self.stuck_ref_y = self.pos_y
            self.stuck_ticks = 0
        else:
            self.stuck_ticks += 1
            if self.stuck_ticks >= 20:
                moved = math.hypot(self.pos_x - self.stuck_ref_x, self.pos_y - self.stuck_ref_y)
                self.stuck_ref_x = self.pos_x
                self.stuck_ref_y = self.pos_y
                self.stuck_ticks = 0

                if moved < 0.15:
                    self.escape_ticks = 11
                    if self.avg_left >= self.avg_right:
                        self.escape_dir = 1.0
                    else:
                        self.escape_dir = -1.0
                    self.avoiding = False
                    self.explore_target = None
                    return

        if self.speedboost_enabled:
            v_max = 1.15
        else:
            v_max = 0.85

        enemy = self.get_closest_enemy()

        # Memoria corta de enemigos
        if enemy is not None and enemy["hp"] <= self.berserk_hp_threshold:
            self.last_enemy_pos = (enemy["x"], enemy["y"])
            self.chase_ticks = 25
            self.last_enemy_weak = True
        elif self.chase_ticks == 0:
            self.last_enemy_weak = False

        if self.evade_ticks > 0:
            self.evade_ticks -= 1
        if self.chase_ticks > 0:
            self.chase_ticks -= 1

        if enemy is not None:
            if enemy["hammer"] and not self.hammer_enabled and enemy["dist"] < 3.5:
                self.danger_pos = (enemy["x"], enemy["y"])
                self.evade_ticks = 20
            elif self.hammer_enabled:
                self.last_enemy_pos = (enemy["x"], enemy["y"])
                self.chase_ticks = 20

        # Control de recarga con histeresis
        if self.battery < 38.0:
            self.recharging = True
        elif self.battery > 82.0:
            self.recharging = False

        target_x = None
        target_y = None
        ram_enemy = False

        can_berserk_now = (
            enemy is not None
            and enemy["hp"] <= self.berserk_hp_threshold
            and (not enemy["hammer"] or self.hammer_enabled or self.health > 55)
        )
        can_berserk_mem = (
            enemy is None
            and self.last_enemy_weak
            and self.chase_ticks > 0
            and self.last_enemy_pos is not None
        )

        # Seleccion de estado por prioridad
        if self.battery < 15.0 and len(self.known_chargers) > 0:
            self.set_state("RECHARGE")
            self.ram_retreat_ticks = 0
            c = self.get_closest_point(self.known_chargers)
            target_x, target_y = c[0], c[1]

        elif can_berserk_now or can_berserk_mem:
            self.set_state("BERSERK")
            self.explore_target = None

            if enemy is not None:
                ex, ey = enemy["x"], enemy["y"]
                angle_to_enemy = math.atan2(ey - self.pos_y, ex - self.pos_x)
                angle_err = self.normalize_angle(angle_to_enemy - self.gamma)

                if self.ram_retreat_ticks > 0:
                    self.ram_retreat_ticks -= 1
                    if self.min_back_sides > 0.35:
                        v_back = -0.55
                    else:
                        v_back = -0.15
                    w_aim = self.clamp(2.0 * angle_err, -1.6, 1.6)
                    self.send_velocity(v_back, w_aim)
                    return

                if enemy["dist"] < 0.85:
                    self.ram_retreat_ticks = 6
                    w_aim = self.clamp(2.0 * angle_err, -1.6, 1.6)
                    self.send_velocity(-0.55, w_aim)
                    return

                target_x, target_y = ex, ey
                if enemy["dist"] < 1.75:
                    ram_enemy = True
            else:
                self.ram_retreat_ticks = 0
                target_x, target_y = self.last_enemy_pos
                dist_last = math.hypot(self.last_enemy_pos[0] - self.pos_x, self.last_enemy_pos[1] - self.pos_y)
                if dist_last < 0.6:
                    self.chase_ticks = 0
                    self.last_enemy_weak = False

        elif self.evade_ticks > 0 and self.danger_pos is not None and not self.hammer_enabled:
            self.set_state("EVADE")
            dx_away = self.pos_x - self.danger_pos[0]
            dy_away = self.pos_y - self.danger_pos[1]
            away_angle = math.atan2(dy_away, dx_away)
            target_x = self.pos_x + 2.5 * math.cos(away_angle)
            target_y = self.pos_y + 2.5 * math.sin(away_angle)

        elif self.recharging and len(self.known_chargers) > 0:
            self.set_state("RECHARGE")
            c = self.get_closest_point(self.known_chargers)
            target_x, target_y = c[0], c[1]

        elif enemy is not None and (self.hammer_enabled or (not enemy["hammer"] and enemy["hp"] <= 18)):
            self.set_state("ATTACK")
            target_x, target_y = enemy["x"], enemy["y"]
            if enemy["dist"] < 1.75:
                ram_enemy = True

        elif self.hammer_enabled and self.chase_ticks > 0 and self.last_enemy_pos is not None:
            self.set_state("ATTACK")
            target_x, target_y = self.last_enemy_pos
            dist_last = math.hypot(self.last_enemy_pos[0] - self.pos_x, self.last_enemy_pos[1] - self.pos_y)
            if dist_last < 0.6:
                self.chase_ticks = 0

        elif len(self.skill_pos_list) > 0:
            self.set_state("LOOT")
            box = self.get_closest_point(self.skill_pos_list)
            target_x, target_y = box[0], box[1]

        elif enemy is not None and not enemy["hammer"] and enemy["dist"] < 3.0 and (self.health > 35 or enemy["hp"] < self.health):
            self.set_state("ATTACK")
            target_x, target_y = enemy["x"], enemy["y"]
            if enemy["dist"] < 1.75:
                ram_enemy = True

        else:
            self.set_state("EXPLORE")
            need_new_target = False
            if self.explore_target is None:
                need_new_target = True
            else:
                dist_to_target = math.hypot(
                    self.explore_target[0] - self.pos_x,
                    self.explore_target[1] - self.pos_y
                )
                if dist_to_target < 0.6 or self.explore_ticks >= 40:
                    need_new_target = True

            if need_new_target:
                self.explore_target = self.pick_explore_target()
                self.explore_ticks = 0
            else:
                self.explore_ticks += 1

            target_x, target_y = self.explore_target
            v_max = min(v_max, 0.75)

        if self.state != "EXPLORE":
            self.explore_target = None

        # Calculo final de movimiento con evasion de emergencia
        if ram_enemy:
            self.avoiding = False
            v, w = self.compute_go_to_goal(target_x, target_y, v_max=v_max, avoid_obstacles=False)
        else:
            if not self.avoiding and self.min_front < 0.65:
                self.avoiding = True
                if self.avg_left >= self.avg_right:
                    self.turn_dir = 1.0
                else:
                    self.turn_dir = -1.0
                self.explore_target = None
            elif self.avoiding and self.min_front > 0.95:
                self.avoiding = False

            if self.avoiding:
                if self.min_front < 0.30 and self.min_back_sides > 0.40:
                    v = -0.15
                else:
                    v = 0.0
                w = 1.3 * self.turn_dir
            else:
                v, w = self.compute_go_to_goal(target_x, target_y, v_max=v_max, avoid_obstacles=True)

        # Mostrar resumen en terminal cada segundo
        self.status_ticks += 1
        if self.status_ticks >= 10:
            self.status_ticks = 0
            active_skills = []
            if self.hammer_enabled:
                active_skills.append("HAMMER")
            if self.shield_enabled:
                active_skills.append("SHIELD")
            if self.speedboost_enabled:
                active_skills.append("SPEED")
            if len(active_skills) > 0:
                skills_str = "+".join(active_skills)
            else:
                skills_str = "ninguna"

            self.get_logger().info(
                f"[HUD] {self.state} | HP: {self.health} | Bat: {self.battery:.1f}% | Skills: {skills_str}"
            )

        self.send_velocity(v, w)

    # Normaliza un angulo al rango [-pi, pi]
    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    # Acota un valor entre un minimo y un maximo
    def clamp(self, value, min_val, max_val):
        if value > max_val:
            return max_val
        elif value < min_val:
            return min_val
        else:
            return value

    # Devuelve el punto mas cercano al robot de una lista de posiciones
    def get_closest_point(self, point_list):
        best = None
        best_dist = float('inf')
        for p in point_list:
            px = float(p[0])
            py = float(p[1])
            d = math.hypot(px - self.pos_x, py - self.pos_y)
            if d < best_dist:
                best_dist = d
                best = (px, py, d)
        return best

    # Actualiza el estado actual de la maquina de estados
    def set_state(self, new_state):
        if new_state != self.state:
            self.state = new_state

    # Busca el enemigo vivo mas cercano dentro del FOV
    def get_closest_enemy(self):
        best = None
        best_dist = float('inf')

        for p in self.player_pos_list:
            hp = int(p.get("hp", 0))
            if hp <= 0:
                continue

            pos = p.get("pos", None)
            if pos is None or len(pos) < 2:
                continue

            ex = float(pos[0])
            ey = float(pos[1])
            dist = math.hypot(ex - self.pos_x, ey - self.pos_y)

            if dist < best_dist:
                best_dist = dist
                best = {
                    "x": ex,
                    "y": ey,
                    "dist": dist,
                    "hp": hp,
                    "hammer": bool(p.get("Hammer", False)),
                    "shield": bool(p.get("Shield", False)),
                    "speed": bool(p.get("SpeedBoost", False)),
                }

        return best

    # Guarda en memoria los cargadores nuevos sin duplicarlos
    def update_known_chargers(self):
        for c in self.charger_pos_list:
            cx = float(c[0])
            cy = float(c[1])
            already_known = False
            for k in self.known_chargers:
                if math.hypot(cx - k[0], cy - k[1]) < 0.5:
                    already_known = True
                    break
            if not already_known:
                self.known_chargers.append([cx, cy, float(c[2])])

    # Elige un punto aleatorio en una direccion despejada del LiDAR para explorar
    def pick_explore_target(self):
        candidates = []
        best_ray = (0.0, 0.5)
        max_angle = math.radians(90)

        for i in range(len(self.laser_ranges)):
            dist = self.laser_ranges[i]
            ray_angle = self.laser_angle_min + i * self.laser_angle_inc
            if -max_angle <= ray_angle <= max_angle:
                if dist > best_ray[1]:
                    best_ray = (ray_angle, dist)
                if dist >= 2.0:
                    candidates.append((ray_angle, dist))

        if len(candidates) > 0:
            chosen_angle, chosen_dist = random.choice(candidates)
        else:
            chosen_angle, chosen_dist = best_ray

        world_angle = self.gamma + chosen_angle
        step = max(0.5, min(chosen_dist - 0.5, 2.2))
        tx = self.pos_x + step * math.cos(world_angle)
        ty = self.pos_y + step * math.sin(world_angle)
        return (tx, ty)


# Inicializa ROS2 y mantiene el nodo en ejecucion
def main(args=None):
    rclpy.init(args=args)
    node = WarriorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()