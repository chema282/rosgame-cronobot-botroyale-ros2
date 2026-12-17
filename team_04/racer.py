#!/usr/bin/env python3
"""
===============================================================================
ROSGAME — Crono Bot Autonomous Agent (team_04_racer)
Control y Programación de Robots (CyPR) · MAPIR — University of Málaga
===============================================================================
"""
import json
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rosgame_msgs.msg import RosgameTwist
from rosgame_bridge.srv import RosgameRegister

# ==============================================================================
#  TEAM CONFIGURATION
# ==============================================================================
TEAM_ID = "team_04"


class RacerNode(Node):
    def __init__(self):
        super().__init__(f"{TEAM_ID}_racer")

        # --- Robot state vars ---
        self.battery = 100.0
        self.points = 0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.gamma = 0.0
        self.list_coin_pos = []
        self.list_charger_pos = []
        self.scene_ready = False  # Para evitar que navegue a 0,0 antes de recibir moneda

        # --- Parámetros de control y navegación ---
        self.k_angular = 1.4
        self.k_d = 0.35         # amortiguamiento PD para frenar la inercia de giro y evitar zig-zags
        self.v_max = 1.0        # velocidad máxima hacia delante (m/s)
        self.w_max = 1.5        # límite de giro sin saturar/derrapar las ruedas (rad/s)
        self.dt = 0.05
        self.alpha_inercia = 0.15

        self.num_sectores = 9
        self.d_segura = 0.80
        self.k_giro = 0.2
        self.rep_dist = 0.52
        self.rep_ganancia = 2.6

        self.bat_base = 18
        self.bat_k_dist = 2.2
        self.bat_salida = 75

        # --- Estado interno de navegación (inercia, LiDAR y modo actual) ---
        self.v_est = 0.0        # velocidad lineal estimada con inercia del robot
        self.w_est = 0.0        # velocidad angular estimada con inercia del robot
        self.sector_dists = []
        self.sector_angles = []
        self.laser_ready = False
        self.lado_rodear = 0    # 0 = modo normal, +1 = muro a la derecha, -1 = muro a la izquierda
        self.estado = "MONEDAS" # empezamos yendo a por monedas

        # Connect to the game registration service
        self.cli = self.create_client(RosgameRegister, 'register_service')
        while not self.cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().info('Register service not available, waiting...')

        # Register our robot
        self.nick = self.get_name()     # read the launch.name team_04_racer
        self.register_player()

    # ==========================================================================
    #  REGISTRO Y COMUNICACIONES ROS 2
    # ==========================================================================
    def register_player(self):
        """Registers a new player within the game."""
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
                    self.nick = f"{TEAM_ID}_racer_{self.cont}"
                    req.username = self.nick
                    self.cont += 1
                else:
                    # Registration successful
                    self.init_subscribers_and_publishers()
            else:
                self.get_logger().error("Failed to connect to registration service.")

    def init_subscribers_and_publishers(self):
        """Initializes the necessary subscribers and publishers for the robot."""
        # Publishers
        self.pub_cmdvel = self.create_publisher(RosgameTwist, f'/{self.code}/cmd_vel', 1)
        self.create_timer(self.dt, self.control_loop) #20hz
        # Subscribers
        self.sub_laserscan = self.create_subscription(LaserScan, f'/{self.code}/laser_scan', self.process_laser_info, 1)
        self.sub_sceneinfo = self.create_subscription(String, f'/{self.code}/scene_info', self.process_scene_info, 1)

        # Log registration success
        self.get_logger().info(f"== [CyPR] Racer Node '{self.nick}' registered! Implement your strategy and good luck! ==")

    # ==========================================================================
    #  BUCLE PRINCIPAL DE CONTROL (20 Hz)
    # ==========================================================================
    def control_loop(self):
        if not self.scene_ready or not self.list_coin_pos or not self.laser_ready: #Por si la lista de las monedas viene vacía o aun no recibimos na del laser
            return

        # 1. Calcular cargador más cercano y mejor moneda
        dx_ch, dy_ch, dist_ch = self.buscar_cargador_cercano()
        dx_coin, dy_coin, p_coin = self.elegir_moneda()

        # 2. Actualizar estado (MONEDAS <-> IR_A_CARGAR)
        self.actualizar_estado_bateria(dist_ch)

        # Si ya estamos encima del cargador, esperamos recargando orientados a la siguiente moneda
        if self.estado == "IR_A_CARGAR" and dist_ch <= 0.35: #estoy ya encima
            theta_moneda = math.atan2(dy_coin, dx_coin) #apunto ya hacia la moneda para que cuando salga lo haga recto
            theta_giro = self.normalizar_angulo(theta_moneda - self.gamma) #normalizamos el giro entre -pi y pi
            v = 0.0
            w = max(-self.w_max, min(self.w_max, self.k_angular * theta_giro))
            self.publicar_y_predecir(v, w, actualizar_pos=False)
            return

        # 3. Seleccionar el objetivo actual (cargador o moneda) y su ángulo relativo
        if self.estado == "IR_A_CARGAR":
            dx_obj, dy_obj, p_obj = dx_ch, dy_ch, dist_ch
        else:
            dx_obj, dy_obj, p_obj = dx_coin, dy_coin, p_coin

        theta_obj = math.atan2(dy_obj, dx_obj) # Ángulo global hacia el objetivo activo: cargador o moneda.
        theta_giro = self.normalizar_angulo(theta_obj - self.gamma) # Giro relativo desde la orientación actual del robot.

        # 4. Resumir lecturas del LiDAR por zonas y en la dirección del objetivo
        d_frente = min(self.sector_dists[3:6])
        d_der = min(self.sector_dists[0:4])
        d_izq = min(self.sector_dists[5:9])
        d_obj = self.distancia_en_direccion(theta_giro)

        # 5. Decidir salida de seguidor de pared y calcular velocidades (Rama 1 o Rama 2)
        self.actualizar_salida_pared(theta_giro, p_obj, d_obj)

        if self.lado_rodear != 0:
            v, w = self.control_seguidor_pared(d_frente, d_der, d_izq)
        else:
            # theta_giro apunta al cargador si IR_A_CARGAR; en otro caso, a la moneda.
            # La selección del sector libre más alineado con el objetivo se
            # realiza dentro de esta función, en el modo de navegación normal.
            v, w = self.control_navegacion_normal(theta_giro, p_obj, d_obj, d_frente, d_der, d_izq)

        # Frenado suave al llegar al cargador para no pasarse de largo
        if self.estado == "IR_A_CARGAR" and p_obj < 0.8:
            v = min(v, 0.6 * p_obj)

        # 6. Publicar velocidades y actualizar la pose estimada con inercia
        self.publicar_y_predecir(v, w, actualizar_pos=True)

    # ==========================================================================
    #  FUNCIONES AUXILIARES DE DECISIÓN Y NAVEGACIÓN
    # ==========================================================================
    def normalizar_angulo(self, diff_theta):
        """Normaliza un ángulo al rango [-pi, pi]."""
        return math.atan2(math.sin(diff_theta), math.cos(diff_theta))

    def buscar_cargador_cercano(self):
        """Devuelve (dx, dy, distancia) del cargador más cercano."""
        #for para buscar el cargador mas cercano a mi pose
        menor_dist_ch = float('inf')
        dx_ch = dy_ch = dist_ch = 0.0
        for k in self.list_charger_pos:
            dx = k[0] - self.pos_x #recordar qeu con las listas si hago for k in self.list... k tomara la "posicion" del elemento de esa lista, asi que podremo hacer k[0] que tomara el elemento 0 de esa posicion k
            dy = k[1] - self.pos_y
            p = math.hypot(dy, dx)

            if p < menor_dist_ch:
                menor_dist_ch = p
                dx_ch, dy_ch, dist_ch = dx, dy, p
        return dx_ch, dy_ch, dist_ch

    def elegir_moneda(self):
        """Elige la moneda de menor coste (distancia + penalización por giro)."""
        #Ahora hacemos el for para ver todas las monedas y calcular la menor distancia, recordar que las monedas estan en una lista de lista
        menor_coste_mon = float('inf') #Así al principio sea cual sea la moneda será la de menor coste (coste es la variable pensada para que si tiene una moneda delante un poco mas lejos de una detras , pues que siga recto, no pierda tiempo girando y yendo a la de detras)
        dx_coin = dy_coin = p_coin = 0.0
        for c in self.list_coin_pos:
            dx = c[0] - self.pos_x #c[0] es la pos x de esa moneda
            dy = c[1] - self.pos_y #c[1] es la pos xyde esa moneda
            p = math.hypot(dy, dx)
            theta_moneda = math.atan2(dy, dx)
            theta_giro = self.normalizar_angulo(theta_moneda - self.gamma) #normalizamos el giro entre -pi y pi, lo que deberia d egirar para coger esa moneda
            coste = p + self.k_giro * abs(theta_giro) #el coste no es más para que vaya a las monedas que mejor le pillen segun su orientacion
            if coste < menor_coste_mon:
                menor_coste_mon = coste
                dx_coin, dy_coin, p_coin = dx, dy, p
        return dx_coin, dy_coin, p_coin

    def actualizar_estado_bateria(self, dist_ch):
        """Gestiona el cambio entre buscar monedas e ir a cargar."""
        #Ahora tenemos que ver que objetivo tengo, si la moneda o el cargador
        if self.estado == "MONEDAS" and self.battery <= self.bat_base + self.bat_k_dist * dist_ch: #pasamos a buscar cargador, lo hacemos dinamico proque asi cuando este cerca de un cargador, apuro y puedo coger una moneda, pero si estoy lejos pues voy por si me quedo por debajo del 10%
            self.estado = "IR_A_CARGAR"
            self.lado_rodear = 0 #reseteo al modo normal por si acaso
        elif self.estado == "IR_A_CARGAR" and self.battery >= self.bat_salida: #pasamos a buscar MONEDAS
            self.estado = "MONEDAS"
            self.lado_rodear = 0

    def distancia_en_direccion(self, theta_giro):
        """Calcula la distancia del LiDAR en la dirección del objetivo (si está delante)."""
        if abs(theta_giro) > math.pi / 2: #Se traduce a que no esta delante edl rotbot
            return 3.0 #devbolvemos 3 metros , por ejemplo
        k_obj = int((theta_giro + math.pi / 2) / (math.pi / self.num_sectores)) #lo convertimos a su indice de sector (theta iro)
        k_obj = max(0, min(self.num_sectores - 1, k_obj))
        k_ini = max(0, k_obj - 1)
        k_fin = min(self.num_sectores, k_obj + 2) #el final de una lista es exclusivo, por eso hacemos k+2, realmente pilla,os k+1
        return min(self.sector_dists[k_ini : k_fin]) #devolvemos el minimo de una ventana de 3 sectores, mas seguro que devolver el de solo 1 ventana, asi evitamos chocar con las esquinas del lado por culpa del chasis

    def actualizar_salida_pared(self, theta_giro, p_obj, d_obj):
        # ======================================================================
        # BLOQUE A — SALIR DEL SEGUIDOR DE PARED
        # ======================================================================
        if self.lado_rodear != 0:
            # 1) Ya no hay ningún muro cerca (evita dar vueltas en espacio abierto)
            if min(self.sector_dists) > 1.5: #estoy en espacio abierto
                self.lado_rodear = 0
            # 2) El objetivo quedó detrás por el lado LIBRE (no detrás del muro que seguimos), pro ejemolo si estamos sigiendo el muro a nuestra derecha (1) y el objetivo esta a nuestra izq pero detras nuestra
            elif (self.lado_rodear == 1 and theta_giro > math.pi / 2) or (self.lado_rodear == -1 and theta_giro < -math.pi / 2):
                self.lado_rodear = 0
            # 3) El objetivo está delante y su dirección ya está despejada
            elif abs(theta_giro) <= math.pi / 2 and (d_obj > 1.3 or p_obj < d_obj - 0.2):
                self.lado_rodear = 0

    def control_seguidor_pared(self, d_frente, d_der, d_izq):
        # ======================================================================
        # RAMA 1 — MODO SEGUIDOR DE PARED
        #   lado_rodear ==  1 -> muro a nuestra DERECHA   (d_der)
        #   lado_rodear == -1 -> muro a nuestra IZQUIERDA (d_izq)
        # ======================================================================
        if d_frente < 0.65:
            # Pared delante: giramos en el sitio hasta quedar paralelos a ella
            v = 0.0
            w = 1.4 if self.lado_rodear == 1 else -1.4
        else:
            if self.lado_rodear == 1: # muro a la derecha del robot
                d_pared = min(d_der, 1.1) # acotado a 1.1 m para doblar esquinas suave
                w = -1.5 * (d_pared - 0.55) - 0.25 * self.w_est #gracias a los signos pues se da uncontrolde distancia a la pared, se aplica tb amortiguamiento por inercia con el self.w-est
                # Si todavía hay pared cerca delante (< 0.90 m), no girar hacia el muro
                if d_frente < 0.90 and w < 0.0:
                    w = 0.0
            else: # muro a la izquierda del robot
                d_pared = min(d_izq, 1.1) # acotado a 1.1 m para doblar esquinas suave
                w = 1.5 * (d_pared - 0.55) - 0.25 * self.w_est
                if d_frente < 0.90 and w > 0.0:
                    w = 0.0

            # Si frente y lateral están holgados avanzamos rápido; cerca de esquinas frenamos
            v = 0.90 if (d_frente >= 1.0 and d_pared >= 0.45) else 0.60

        w = max(-self.w_max, min(self.w_max, w)) # me aseguro de no pasar los límites
        return v, w

    def control_navegacion_normal(self, theta_giro, p_obj, d_obj, d_frente, d_der, d_izq):
        # ======================================================================
        # RAMA 2 — MODO NORMAL 
        # ======================================================================
        if abs(theta_giro) > math.pi / 2: # Está detrás mía, no busco hueco
            angulo_objetivo = theta_giro
        else:
            # Está delante: pruebo los sectores transitables y elijo el que
            # tiene menor diferencia angular respecto a theta_giro (dirección
            # al objetivo). También se comprueba la distancia de los sectores
            # vecinos para dejar margen al pasar junto a esquinas.
            angulo_objetivo = None
            menor_diff = float('inf')
            for k in range(self.num_sectores):
                ang = self.sector_angles[k]
                k_ini = max(0, k - 1)
                k_fin = min(self.num_sectores, k + 2)
                d = min(self.sector_dists[k_ini : k_fin]) # margen para pasar por esquinas
                if d > self.d_segura or p_obj < d - 0.2: #la segunda condicione es para coger monedas pegadas a muros, ej moneda a 0.45 y pared a 0.7, 0.45<0.5 e iria a por ella
                    diff = abs(ang - theta_giro)
                    if diff < menor_diff: #escogemos el sector con el angulo mas cercano a theta giro (desvio minimo)
                        menor_diff = diff
                        angulo_objetivo = ang

        if angulo_objetivo is None: # ningún sector libre delante: activamos seguidor de pared
            if d_izq < d_der - 0.15: 
                self.lado_rodear = -1   # muro más cerca a la izquierda
            elif d_der < d_izq - 0.15:
                self.lado_rodear = 1    # muro más cerca a la derecha
            else: # no hay mucha idfrercnia, llego praccticamente de frente
                self.lado_rodear = 1 if theta_giro >= 0 else -1 #rodeo hacia el lado donde esta el objetivo
            v = 0.0
            w = 1.4 if self.lado_rodear == 1 else -1.4
            return v, w # nos salimos pq el anguo objetivo es none

        if abs(theta_giro) <= math.pi / 2: # enfrente mía
            desvio = abs(angulo_objetivo - theta_giro) #recuerda thetagiro es el angulo haciua la meta ideal y angulo_objetivo alguno al mejor hueco libre
            if desvio < 0.20:
                # Si el desvío es menor que 0,20 rad, apuntamos directamente
                # al objetivo en vez de al centro del sector, evitando pequeños
                # cambios de dirección que pueden producir zigzag.
                angulo_objetivo = theta_giro # el sector elegido está alineado: apuntamos directo
            elif desvio > 0.45 and d_obj < 0.95 and p_obj > d_obj + 0.15: 
                # Hay un muro entre el robot y el objetivo que nos obliga a girar bastante, solo empiezo a seguir el muro cuando esoty cerca a el (d_obj<0.95) y confirmamos que el objetivo esta detras del muro (p_obj > d_obj +0.15)
                # si el hueco libre queda a la izq del objetivo (angulo_objetivo >= theta_giro),
                # esquivamos hacia la izq y el muro queda a nuestra DERECHA (+1); si no, a la IZQUIERDA (-1)
                self.lado_rodear = 1 if angulo_objetivo >= theta_giro else -1

        # Control PD: proporcional al error angular menos amortiguamiento por inercia
        w = self.k_angular * angulo_objetivo - self.k_d * self.w_est #giramos mas rapido cuanto mayor es el error angular, OJO, tb frenamos el giro usando la velocidad angular estimada actual. Asi evitamos zigzags al encarar una moneda. Cuando estamos kmuy torcidos, angulo obetivo es grande y por tanto gana el termino propor pero cuando estamos cerca, gana el derivavito haciendo qeu frenemos
        if d_der < self.rep_dist:
            w += self.rep_ganancia * (self.rep_dist - d_der) # repulsión suave al lado contrario, proporcianl a cuanto hemos invadido esa zona gracias a la resta
        if d_izq < self.rep_dist:
            w -= self.rep_ganancia * (self.rep_dist - d_izq)

        w = max(-self.w_max, min(self.w_max, w)) # de nuevo para no pasar límites
        if abs(angulo_objetivo) > 0.80:
            v = 0.0 # solo gira en el sitio si el objetivo está muy ladeado (> ~46 grados)
        else:
            v = self.v_max * (math.cos(angulo_objetivo) ** 2) # curva suave sin escalón brusco
            # Si estamos cerca del objetivo (< 1.2 m) y algo torcidos (> 14 grados):
            # bajamos v al 35% en vez de parar en seco, para girar cerrado sin hacer curva abierta
            # ni quedarnos congelados si una pared nos impide apuntar recto del todo
            if p_obj < 1.2 and abs(angulo_objetivo) > 0.25:
                v = v * 0.35 #asi solucionamos el problema de orbitar las moendas cuandoe stan cerca
            if d_frente < 0.45:
                v = 0.0                      # anula la v anterior: frenazo total
            elif d_frente < 1.0:
                v = v * (d_frente)     # rebaja la v anterior proporcionalmente

        return v, w

    def publicar_y_predecir(self, v, w, actualizar_pos=True):
        """Publica el comando de velocidad y actualiza la pose estimada con inercia."""
        #Publicar velocidades al robot
        msg = RosgameTwist()
        msg.code = self.code
        msg.vel.linear.x = float(v)
        msg.vel.angular.z = float(w)

        #Para que el robot no ande ciego, porque scene info se actualzia cada segundo pero yo saco velocidades cada 20ms, pues voy calculando donde estoy
        # cada 50 ms para no ir haciendo zig zags al tener que esperar cada segundo una actualización: Así cuando llegue esta pues se actualiza simplemente la pos actual, corregimios
        # Predicción con filtro sencillo de inercia para no adelantarnos al giro real del robot
        self.v_est = self.v_est + self.alpha_inercia * (v - self.v_est) # equivale a self.v_est = 0.85 * self.v_est + 0.15 * v,mi nueva velocidad estimada es el 85% de la velocidad que ya llevaba (inercia) + el 15% de la velocidad nueva que acabo de pedir, basicamente pq como se ejecuta cada 50ms, es imposible pasar ded 0 a 1m/s por ejemplo en tan ooco tiempo. Asi predecimos mejor la pose hasta uqe nos llega la correciojn
        self.w_est = self.w_est + self.alpha_inercia * (0.9 * w - self.w_est) # self.w_est = 0.85 * self.w_est + 0.15 * (0.9 * w),igual que arriba pero le metemos el 0.9 porque por el derrape o rozamiendo, el robot real suele girar un pelin menos
        self.gamma = self.gamma + self.w_est * self.dt # actualizo con inercia porque scene_info llega cada 1 s
        if actualizar_pos: #false cuando estoy encima del cargador para evitar problemas con el filtro de ineria
            self.pos_x = self.pos_x + self.v_est * math.cos(self.gamma) * self.dt
            self.pos_y = self.pos_y + self.v_est * math.sin(self.gamma) * self.dt
        self.pub_cmdvel.publish(msg)

    # ==========================================================================
    #  CALLBACKS DE SENSORES (LiDAR Y ESCENA)
    # ==========================================================================
    def process_laser_info(self, msg: LaserScan):
        #Recortamos para que solo mire de -90 a 90. Para ello calculamos la distancia en angulos desde el angulo minimo hasta +-90
        # y lo dividimos por el incremento de angulos para sacar el indice en el cual empieza +-90 (redondeamos con int)
        ini = int((-math.pi / 2 - msg.angle_min) / msg.angle_increment)
        fin = int((math.pi / 2 - msg.angle_min) / msg.angle_increment)
        rangos_brutos = msg.ranges[ini:fin]
        #Ahora filtrtamos los rangos por posibles errores en los rangos
        rangos = []
        for r in rangos_brutos:
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                rangos.append(msg.range_max)
            else:
                rangos.append(r)

        tam = len(rangos) // self.num_sectores #vemos cuantos rayos caben en cada sector
        dists = []
        angles = []
        for k in range(self.num_sectores):
            trozo = rangos[k * tam : (k + 1) * tam] #Sacamos el trozo
            dists.append(min(trozo))
            ang = -math.pi / 2 + (k + 0.5) * (math.pi / self.num_sectores) #el k+0.5 es para asi coger el angulo CENTRAL DEL SECTOR. Tenemos uqe sumar -90 grados porqeu es de donde empezamos, a la derecha.
            #Si no lo hicieramos obviamos la derecha ya que en el primer K seria 0.5 *tamaño sector, dando positivo pq pensaria que empezamso desde 0 grados
            angles.append(ang)

        self.sector_dists = dists
        self.sector_angles = angles
        self.laser_ready = True

    def process_scene_info(self, msg: String):
        # Scene info processing: Robot Pose, Battery lvl, Points, FOV (chargers, coins)
        try:
            # Data format is JSON
            scene_data = json.loads(msg.data)

            # Get current battery level
            self.battery = float(scene_data.get("Battery_Level", 100.0))

            # Get current number of points (+coins-collisions)
            self.points = int(scene_data.get("Points", 0))

            # Get current robot pose
            pose = scene_data.get("Robot_Pose", {})
            self.pos_x = float(pose.get("x", 0.0))
            self.pos_y = float(pose.get("y", 0.0))
            self.gamma = float(pose.get("gamma", 0.0))

            # Get current field of view (FOV) information
            fov = scene_data.get("FOV", {})

            # Charger Positions
            all_chargers = fov.get("Chargers_Positions", [])
            self.list_charger_pos = all_chargers

            # Coins
            all_coins = fov.get("Coins_Positions", [])
            self.list_coin_pos = all_coins

            self.scene_ready = True

        except Exception as e:
            self.get_logger().error(f"[RACER] Error parsing JSON payload: {e}")

        self.get_logger().info(f"Estado: {self.estado} | Bateria: {self.battery:.1f}% | Puntos: {self.points}")


# ==============================
#             MAIN
# ==============================
def main(args=None):
    rclpy.init(args=args)
    node = RacerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
