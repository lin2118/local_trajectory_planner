#obstacle array dependency for DWA 
import rclpy
from rclpy.node import Node
from rclpy.time import Time
import math
from std_msgs.msg import Bool
from nav_msgs.msg import Odometry, Path
from ackermann_msgs.msg import AckermannDrive
from custom_msg.msg import ObstacleArray
 
 
def quaternion_to_euler(q_x, q_y, q_z, q_w):
 
    """Convert quaternion to roll, pitch, yaw."""
    roll = math.atan2(2*(q_w*q_x + q_y*q_z), 1 - 2*(q_x*q_x + q_y*q_y))
    pitch = math.asin(2*(q_w*q_y - q_z*q_x))
    yaw = math.atan2(2*(q_w*q_z + q_x*q_y), 1 - 2*(q_y*q_y + q_z*q_z))
    return roll, pitch, yaw
 
 
def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))
 
 
class TrajectoryController(Node):
 
    def __init__(self):
        super().__init__("trajectory_controller")
 
        # Subscribers
        self.sub_localization = self.create_subscription(Odometry, "/odom", self.callbackLocalization, 10) 
        self.sub_planner = self.create_subscription(Path, "/planned_path", self.callbackPlanner, 10)
        self.sub_signal = self.create_subscription(Bool, "/traffic_light_go", self.callbackSignal, 10)
        self.sub_obstacle = self.create_subscription(Bool, "/obstacle_on_path", self.callbackObstacle, 10)
        self.sub_filtered_obstacles = self.create_subscription(ObstacleArray,"/filtered_obstacles",self.callbackFilteredObstacles,10)

        # Publishers
        self.pub_ackermann = self.create_publisher(AckermannDrive, "/ackermann_drive", 10)
        self.pub_destReached = self.create_publisher(Bool, "/dest_reached", 10)
 
        # Timer
        self.timer = self.create_timer(0.0333, self.timer_callback)  # 30 Hz
        #self.timer = self.create_timer(0.0666, self.timer_callback)  # 15 Hz
 
        # State
        self.have_odom = False
        #self.new_odom = False
        self.have_path = False
        self.desiredPath = []
        self.current_index = 0
        self.path_completed = False
        self.traffic_light_go = True
        self.obstacle_on_path = False   
 
        # Robot state
        self.currentPosition = None
        self.currentOrientation = None
        self.yaw = 0.0
        self.vel = 0.0
        # ===== DWA OVERLAY (STAGE-1) =====
        self.use_dwa = False
        self.dwa_state = "idle"        # idle | avoid_obstacle

        self.dwa_target_world = None  # (x, y)
        self.dwa_target_reached = False
        # ===== DWA OBSTACLE LATCH (AC-5) =====
        self.dwa_obs_latched = False
        self.latched_obs_local = None   # (lx, ly)
        self.latched_obs_world = None   # (wx, wy)

        self.sub_use_dwa = self.create_subscription(
            Bool, "/use_dwa", self.callback_use_dwa, 10
        )
        # Control settings
        self.wheelbase = 0.50
        self.speed_nominal = 0.40  #0.50, 0.30, 0.40,0.35
        self.minimum_speed = 0.1
        # For 0.10 m waypoint spacing
        self.waypoint_tolerance = 0.15     # 0.25 increase
        self.final_stop_tolerance = 0.25   #0.50, 0.45(faced less jitters), # stop when within 45 cm of last waypoint, 0.45,0.30, 0.25, 0.1
        self.last_pub_speed = 0.1
 
        # lookahead parameters
        self.L_min = 0.45 #0.35, 0.45
        self.L_max = 0.50  # more than way point spacing, 1.00, 0.90, 0.80, 0.70
        self.kv = 0.5  #0.8 velocity gain
        
        self.get_logger().info("Trajectory Controller initialized.")
 
    #Call back method for localization
    def callbackLocalization(self, msg):

        self.currentPosition = msg.pose.pose.position
        self.currentOrientation = msg.pose.pose.orientation
        _, _, self.yaw = quaternion_to_euler(
            self.currentOrientation.x,
            self.currentOrientation.y,
            self.currentOrientation.z,
            self.currentOrientation.w
        )
 
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.vel = math.hypot(vx, vy)
        self.have_odom = True
        self.get_logger().info(
            f"Received odometry current position: x={self.currentPosition.x:.2f}, y={self.currentPosition.y:.2f}, z={self.currentPosition.z: .2f}")
 
    #Call back method for Path PLanner
    def callbackPlanner(self, message):
 
        # if self.path_completed:
        #     self.get_logger().info("Path is already completed, Not taking new path")
        #     return
        path = [(pose.pose.position.x, pose.pose.position.y)
                for pose in message.poses]
 
#        if not self.have_path:           #self.have_path = True
        self.current_index = 0
        self.desiredPath = path
        self.have_path = len(self.desiredPath) > 1

    # final goal
        goal_x, goal_y = self.desiredPath[-1]
        if self.currentPosition is not None:
            goalDistance = math.hypot(goal_x - self.currentPosition.x, goal_y - self.currentPosition.y)
            self.get_logger().info(f"Distance to final waypoint = {goalDistance:.2f} m.")
        else:
            self.get_logger().warn("Path received before odom, distance to goal not computed yet.")
        

        # command to see all the way points of the planned path
        self.get_logger().info(f"Received planned trajectory with {len(self.desiredPath)} points")
        self.get_logger().info("Waypoints received from Path Planner:")
        for i, (x, y) in enumerate(self.desiredPath):
            self.get_logger().info(f"  [{i}] x={x:.2f}, y={y:.2f}")
#        else:
            # ignore same or repeated published path
#            pass
 
    #Call back method for Signal Identifier
    def callbackSignal(self, msg):
 
        self.traffic_light_go = msg.data                    
        if self.traffic_light_go:                           #traffic_light_go = True = Green light
            self.get_logger().warn("Green light --> continue")
 
        else:
            self.get_logger().warn("Red light --> stopping")
 
 
 
    #Call back method for Obstacle Detection
    def callbackObstacle(self, msg):
        if self.use_dwa:
            return
        self.obstacle_on_path = msg.data
         
        if self.obstacle_on_path:   # False
            self.get_logger().warn("Obstacle Detected!")
                        
        else:
            self.get_logger().warn("Path is clear, keep driving")
            
    def callback_use_dwa(self, msg):
        if msg.data:
            self.use_dwa = True
            self.dwa_state = "avoid_obstacle"
            # RESET latch
            self.obstacle_on_path=False
            self.dwa_obs_latched = False
            self.latched_obs_local = None
            self.latched_obs_world = None
            self.dwa_target_world = None
            self.get_logger().warn("[DWA] Manual activation → avoid_obstacle state")

        
    #Main timer call back method
    def timer_callback(self):
        # ===== DWA MODE OVERRIDE =====
        if self.use_dwa:
            self.run_dwa_avoid_obstacle()
            return
        #waits until both odom and path are received    
        if not (self.have_odom and self.have_path):
            self.get_logger().info("Waiting for odom and path...")
            self.stop_motion()
            return
 
        #signal identifier condition
        if not self.traffic_light_go:                       #traffic_ight_go = False = Red light
            self.get_logger().warn("Signal is Red, stop")
            self.stop_robot(False)
            return
        
        #Obstacle Detection condition
        if self.obstacle_on_path:
            self.get_logger().warn("Obstacle Detected, Stopping!")
            self.stop_robot(False)
            return
 
        #calculates the total distance from initial poisition to goal(destinantion)
        #self.new_odom = False
        cur_x = self.currentPosition.x
        cur_y = self.currentPosition.y
        goal_x, goal_y = self.desiredPath[-1]
        dist_to_goal = math.hypot(goal_x - cur_x, goal_y - cur_y)
 
        #stopping condition for robot once it reaches goal.
        if dist_to_goal < self.final_stop_tolerance:
            self.path_completed = True
            self.have_path = False
            self.stop_robot(True)
            #self.timer.cancel()  
            return
 
        #update waypoint selection
        self.update_current_index(cur_x, cur_y, self.yaw)
 
        self.current_index = max(0, min(self.current_index, len(self.desiredPath) - 1))
 
        # Calculating lookahead distance
        Ld = self.L_min + self.kv * self.vel    #0.45 * 0.5 *
        Ld = max(self.L_min, min(Ld, self.L_max))
 
        cx, cy = self.find_carrot(Ld)
 
        theta_target = math.atan2(cy - cur_y, cx - cur_x)
        alpha = normalize_angle(theta_target - self.yaw)
        dist_carrot = math.hypot(cx - cur_x, cy - cur_y)
 
        if dist_carrot < 0.10:      #try to change this less than 0.20 and also greater than 0.05 (for deviation left right in rviz2)
            delta = 0.0
        else:
            delta = math.atan2(2.0 * self.wheelbase *math.sin(alpha) / dist_carrot, 1.0)    #pure pursuit formula
 
        delta_deg = max(-30.0, min(math.degrees(delta), 30.0))
        #reversed_delta = delta_deg * (-1.0)
 
        # Base speed
        speed = self.speed_nominal      #0.50
        
        """Quadratic velocity reduction for curved path"""
        #ratio = (abs(reversed_delta) / 30.0)**2
        ratio = (abs(delta_deg) / 30.0)**2
        speed = self.speed_nominal - ( self.speed_nominal - self.minimum_speed ) * ratio
 
        #when reaching destination reduce the speed gradually.
        if dist_to_goal < 1.0:
            speed = speed * (dist_to_goal / 1.0)   
         
        speed = max(self.minimum_speed , speed)
        #publisiing calculated steering_angle and speed to ackermann_drive
        drive = AckermannDrive()
        #drive.steering_angle = float(reversed_delta)
        drive.steering_angle = float(delta_deg)
        drive.speed = float(speed)
        #cmd_speed = 0.5
        #drive.speed = float(cmd_speed)	    
        #drive.speed = float(0.5)       #for testing the gap
        self.pub_ackermann.publish(drive)
        self.get_logger().info(
 
            f"Current (x,y)=({cur_x:.2f},{cur_y:.2f}) | Carrot=({cx:.2f},{cy:.2f}) | Distance to carrot={dist_carrot:.2f}m | Ld={Ld:.2f} | "
            f"yaw={math.degrees(self.yaw):.1f} | Alpha={math.degrees(alpha):.1f} | "
            f"Steer={delta_deg :.1f} | Speed={speed:.2f}m/s | Distance to goal = {dist_to_goal:.2f}m"
 
        )        
          
    def update_current_index(self, cur_x: float, cur_y: float, yaw: float):
        """
        1. Try standard 'within tolerance' increment.
        2. If that fails, re-align to the closest waypoint that lies
           in front of the robot (dot-product test).
        This prevents getting stuck on a waypoint that is now behind.
        """
 
        if not self.desiredPath:
            return
 
        last_idx = len(self.desiredPath) - 1
 
        # Already at final waypoint → nothing to do
        if self.current_index >= last_idx:
            return
 
        # 1) Normal incremental logic (do not miss close waypoint)
        target_x, target_y = self.desiredPath[self.current_index]
        dx = target_x - cur_x
        dy = target_y - cur_y
        waypoint_dist = math.hypot(dx, dy)
 
        if waypoint_dist < self.waypoint_tolerance:
            self.current_index += 1
            new_x , new_y = self.desiredPath[self.current_index]
            self.get_logger().info(
                f" waypoint_distance = {waypoint_dist} | Switching to waypoint {self.current_index}/{last_idx} |"
                f" new waypoint (x,y)= {new_x},{new_y}"
                )
            return
        
        best_idx = self.find_closest_ahead_waypoint(cur_x, cur_y, yaw)
 
        if best_idx > self.current_index:
            self.get_logger().warn(
                f"Re-aligning waypoint index from {self.current_index} to {best_idx}"
            )
            self.current_index = best_idx
    def find_closest_ahead_waypoint(self, cur_x: float, cur_y: float, yaw: float, search_window: int = 30, ) -> int:
        """
        Find the closest waypoint that lies in front of the robot, using a
        dot-product heading test. If no such waypoint is found in the window,
        fall back to the globally closest waypoint.
        """
 
        if not self.desiredPath:
            return 0
 
        heading_x = math.cos(yaw)
        heading_y = math.sin(yaw)
 
        start_idx = self.current_index
        end_idx = min(len(self.desiredPath), start_idx + search_window)
 
        best_idx = start_idx
        best_dist = float("inf")
        found_ahead = False
 
        for i in range(start_idx, end_idx):
            wp_x, wp_y = self.desiredPath[i]
            dx = wp_x - cur_x
            dy = wp_y - cur_y
 
            # Dot product between path vector and heading
            dot = dx * heading_x + dy * heading_y
 
            # Require waypoint to be generally in front of the robot
            if dot <= 0.0:
                continue
 
            dist = math.hypot(dx, dy)
 
            if dist < best_dist:
                best_dist = dist
                best_idx = i
                found_ahead = True
 
        if found_ahead:
            return best_idx
 
        # Fallback: no "ahead" waypoint found in window.
        # Return globally closest waypoint (rare, but keeps us robust).
        global_best_idx = 0
        global_best_dist = float("inf")
        for i, (wp_x, wp_y) in enumerate(self.desiredPath):
            d = math.hypot(wp_x - cur_x, wp_y - cur_y)
            if d < global_best_dist:
                global_best_dist = d
                global_best_idx = i
 
        return global_best_idx
    
    def find_carrot(self, Ld: float):
        """
        Return a carrot that is EXACTLY one of the waypoints (no interpolation).

        Strategy (Option 1):
        - Start from current_index
        - Walk forward along the path accumulating segment lengths
        - Return the first waypoint where accumulated distance >= Ld
        """
        if not self.desiredPath:
            return (0.0, 0.0)

        last_idx = len(self.desiredPath) - 1
        if self.current_index >= last_idx:
            return self.desiredPath[last_idx]

        accum = 0.0
        for i in range(self.current_index, last_idx):
            x1, y1 = self.desiredPath[i]
            x2, y2 = self.desiredPath[i + 1]
            seg = math.hypot(x2 - x1, y2 - y1)

            if seg <= 1e-9:
                continue

            accum += seg

            # no interpolation
            if accum >= Ld:
                return (x2, y2)

        # fallback: last waypoint
        return self.desiredPath[last_idx]
    
    def callbackFilteredObstacles(self, msg):
        # AC-5: latch ONLY ONCE when DWA is active
        if not self.use_dwa or self.dwa_obs_latched:
            return

        if not msg.obstacles:
            return

        if self.currentPosition is None:
            return

        obs = msg.obstacles[0]

        # World coordinates
        wx, wy = obs.cx, obs.cy

        # Convert to vehicle frame
        dx = wx - self.currentPosition.x
        dy = wy - self.currentPosition.y

        lx = math.cos(-self.yaw) * dx - math.sin(-self.yaw) * dy
        ly = math.sin(-self.yaw) * dx + math.cos(-self.yaw) * dy

        self.latched_obs_world = (wx, wy)
        self.latched_obs_local = (lx, ly)
        self.dwa_obs_latched = True

        self.get_logger().warn(
            f"[DWA] Obstacle LATCHED | world=({wx:.2f},{wy:.2f}) local=({lx:.2f},{ly:.2f})"
        )

    def run_dwa_avoid_obstacle(self):
        # Safety guard
        if self.currentPosition is None or self.yaw is None:
            return

        # Step 1: compute target ONCE
        if not self.dwa_obs_latched:
            return
        if self.dwa_target_world is None:
            if not self.desiredPath:
                self.get_logger().warn("[DWA] No global path available to compute target")
                return
            self.compute_lateral_dwa_target()
            if self.dwa_target_world is None:
                self.get_logger().warn("[DWA] Failed to compute lateral DWA target")
                return

        tx, ty = self.dwa_target_world
        rx = self.currentPosition.x
        ry = self.currentPosition.y

        dist = math.hypot(tx - rx, ty - ry)
        #self.get_logger().info(f"[DWA] Distance to lateral target = {dist:.2f} m")
        # Step 2: stop if target reached
        if dist < 0.20:
            self.stop_motion()
            self.get_logger().warn(f"[DWA] Lateral target reached | dist={dist:.2f}: STOP")
            return

        # Step 3: steer toward target # AC8: deterministic steering away from obstacle
        dx = tx - rx
        dy = ty - ry
        target_yaw = math.atan2(dy, dx)
        yaw_error = normalize_angle(target_yaw - self.yaw)

        steer = math.degrees(
            math.atan2(2.0 * self.wheelbase * math.sin(yaw_error), dist)
        )
        _, ly = self.latched_obs_local #Bias steering away from obstacle
        bias=-15.0 if ly>0 else 15.0
        steer+=bias
        steer = max(-30.0, min(30.0, steer))
        drive = AckermannDrive()
        #drive.speed = 0.30
        speed = 0.30
        if dist < 1.0:
            speed *= dist / 1.0
        speed = max(0.10, speed)
        drive.speed = speed
        drive.steering_angle = steer
        self.pub_ackermann.publish(drive)

        self.get_logger().info(
            f"[DWA] avoid_obstacle | "
            f"dist={dist:.2f} | "
            f"steer={steer:.1f} deg | "
            f"yaw_err={math.degrees(yaw_error):.1f} deg | "
            f"ly={ly:.2f}"
        )

    def compute_lateral_dwa_target(self):
        if not self.desiredPath or self.current_index >= len(self.desiredPath) - 1:
            return

        # Pick waypoint BEYOND obstacle
        # Find first waypoint beyond obstacle (in vehicle frame)
        obs_lx, _ = self.latched_obs_local

        idx = None
        for i in range(self.current_index, len(self.desiredPath)):
            px_i, py_i = self.desiredPath[i]

            dx = px_i - self.currentPosition.x
            dy = py_i - self.currentPosition.y

            lx = math.cos(-self.yaw) * dx - math.sin(-self.yaw) * dy

            if lx > obs_lx + 0.5:
                idx = i
                break

        if idx is None:
            idx = len(self.desiredPath) - 1

        px, py = self.desiredPath[idx]
        '''
        idx = min(self.current_index + 10, len(self.desiredPath) - 1)
        px, py = self.desiredPath[idx]'''

        # Obstacle must already be latched / known
        if not hasattr(self, "latched_obs_local") or self.latched_obs_local is None:
            self.get_logger().warn("[DWA] No obstacle latched yet")
            return

        _, ly = self.latched_obs_local

        # AC8: steering direction logic
        lateral_sign = -1.0 if ly > 0 else 1.0   # left obstacle → shift right

        # Path heading
        prev_x, prev_y = self.desiredPath[self.current_index]
        path_yaw = math.atan2(py - prev_y, px - prev_x)

        offset = 0.45
        tx = px + lateral_sign * offset * math.sin(path_yaw)
        ty = py - lateral_sign * offset * math.cos(path_yaw)

        self.dwa_target_world = (tx, ty)

        self.get_logger().warn(
            f"[DWA] Lateral target set at ({tx:.2f}, {ty:.2f}) | ly={ly:.2f}"
        )


    def stop_motion(self):
 
        drive = AckermannDrive()
        drive.steering_angle = 0.0
        drive.speed = 0.0
        self.pub_ackermann.publish(drive)
        self.get_logger().info("stop!stop!stop!.")
 
    def stop_robot(self, reached):
        self.stop_motion()
        msg = Bool()
        msg.data = reached
        self.pub_destReached.publish(msg)
 
        if reached:                              
            self.get_logger().info("Destination reached! robot stopped.")
            self.path_completed = True  # Switched on for only one path.
 
        else:
            self.get_logger().info("Robot stopped due to signal/obstacle.")
 
 
def main(args=None):
 
    rclpy.init(args=args)
    node = TrajectoryController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
 
 
if __name__ == "__main__":
    main()
 
 
 
 
 
 

