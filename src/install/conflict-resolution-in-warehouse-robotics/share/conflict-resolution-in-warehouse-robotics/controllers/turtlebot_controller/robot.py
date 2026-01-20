from controller import Supervisor, Robot, Motor 
import numpy as np 
import math 
import time
import os   
import sys
import ast

sys.path.append('..')
import params

from utils import STATE, normalize_angle, check_vel_limits, speed_transformation

class Controller(Supervisor): 
    def __init__(self):
        super(Supervisor, self).__init__() 
        self.robot = self.getFromDef(self.getSelf().getDef())

        # Motors 
        self.leftMotor = self.getDevice('left_wheel_joint')
        self.rightMotor = self.getDevice('right_wheel_joint')
        self.leftMotor.setPosition(float('inf'))
        self.rightMotor.setPosition(float('inf'))
        self.leftMotor.setVelocity(0.0)
        self.rightMotor.setVelocity(0.0)   
        
        # This robot's state 
        self._robot_state = STATE.STOP

        self.path = self.wait_for_path(timeout=5.0)
        self.goal = self.path[-1] if self.path else None
        self.conflict_counter = {
            "distance": 0,
            "velocity": 0
        }
        self.current_target_index = 0 

        if self.path:
            self._robot_state = STATE.MOVE

    def wait_for_path(self, timeout=5.0):
        """
        Waits for path data to appear in customData field.
        Returns parsed path or empty list if timeout is exceeded.
        """
        field = self.robot.getField("customData")
        start_time = time.time()

        while self.step(params.TIME_STEP) != -1:
            data = field.getSFString()
            if data and len(data) > 2:  # crude check for non-empty path like "[[x, y], ...]"
                try:
                    path = ast.literal_eval(data)
                    if isinstance(path, list) and len(path) > 0:
                        return path
                except Exception as e:
                    print("Path parse error:", e)

            if time.time() - start_time > timeout:
                print("Timed out waiting for path.")
                break
        return []
        
    def navigate_to(self, target, pos_threshold=0.1) -> bool:
        """
        Navigate to the target position using proportional control.

        Args:
            target (tuple): Target position as (x, y).
            pos_threshold (float): Threshold for reaching the target position.

        Returns:
            bool: reached
        """
        pos = self.robot.getPosition()
        rot = np.array(self.robot.getField('rotation').getSFRotation())             
        theta = rot[3] * np.sign(rot[2])

        dx = target[0] - pos[0]
        dy = target[1] - pos[1]

        error_linear = np.sqrt(dx**2 + dy**2)
        error_angular = normalize_angle(np.arctan2(dy, dx) - theta)

        if error_linear < pos_threshold:
            self.leftMotor.setVelocity(0)
            self.rightMotor.setVelocity(0)
            return True
        
        v = params.kp_linear * error_linear
        omega = params.kp_angular * error_angular
        v, omega = check_vel_limits(v, omega)
        left_speed, right_speed = speed_transformation(v, omega)

        self.leftMotor.setVelocity(left_speed)
        self.rightMotor.setVelocity(right_speed)
        return False
    
    def calc_remaining_path_length(self) -> float:
        """
        Calculate the remaining path length from the robot's current position to the goal.

        Returns:
            float: Remaining path length.
        """
        robot_pos = self.robot.getPosition()
        distance_to_goal = 0.0
        for step in self.path[self.current_target_index:]:
            distance_to_goal += np.sqrt((step[0] - robot_pos[0])**2 + (step[1] - robot_pos[1])**2)
        return distance_to_goal
    
    def detect_conflict_path_distance(self, previous_distance, current_distance) -> bool:
        """
        Detect conflicts based on path distance.
        If the progress is less than a threshold, increment conflict counter.
        """
        if previous_distance is None:
            return False
        
        progress = previous_distance - current_distance
        if progress < params.progress_threshold:
            self.conflict_counter["distance"] += 1
            if self.conflict_counter["distance"] > params.conflict_threshold:
                return True
        else:
            self.conflict_counter["distance"] = 0

    def detect_conflict_velocity(self, v_left, v_right) -> bool:
        """
        Detect conflicts based on velocity.
        If the robot is not moving or moving too slowly, increment conflict counter.
        """
        v = (v_left + v_right) / 2.0
        omega = (v_right - v_left) * params.r_wheel / params.T_wheels
        if v < params.p_max_lin_vel / 10 and omega < params.p_max_angular_vel / 10:
            self.conflict_counter["velocity"] += 1
            if self.conflict_counter["velocity"] > params.conflict_threshold:
                return True
        else:
            self.conflict_counter["velocity"] = 0
        return False
              
    def run(self): 
        reached = False
        previous_distance = self.calc_remaining_path_length()
        # feedback loop
        pass
        while self.step(params.TIME_STEP) != -1:
            if self._robot_state == STATE.STOP:
                self.leftMotor.setVelocity(0)
                self.rightMotor.setVelocity(0)
                continue

            elif self._robot_state == STATE.MOVE:
                if self.path and self.current_target_index < len(self.path):
                    target = self.path[self.current_target_index]
                    reached = self.navigate_to(target)
                    if reached:
                        self.current_target_index += 1
                        self.conflict_counter = {"distance": 0, "velocity": 0}
                        if self.current_target_index >= len(self.path):
                            self._robot_state = STATE.STOP
                            print("Reached final goal.")
                    else:  # Conflict detection logic
                        current_distance = self.calc_remaining_path_length()
                        if self.detect_conflict_path_distance(previous_distance, current_distance):
                            print("Conflict detected: path distance conflict.")
                            self._robot_state = STATE.CONFLICT
                        if self.detect_conflict_velocity(self.leftMotor.getVelocity(), self.rightMotor.getVelocity()):
                            print("Conflict detected: velocity conflict.")
                            self._robot_state = STATE.CONFLICT
                        previous_distance = current_distance
            elif self._robot_state == STATE.CONFLICT:
                # TODO: Handle conflict resolution logic here
                self.leftMotor.setVelocity(0)
                self.rightMotor.setVelocity(0)
                break
            
        

if __name__=='__main__':
    controller = Controller() 
    try:    
        controller.run() 
    finally:
        pass
        