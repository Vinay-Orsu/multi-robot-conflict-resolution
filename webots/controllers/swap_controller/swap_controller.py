from controller import Robot
import math
import matplotlib.pyplot as plt

TIME_STEP = 64
MAX_SPEED = 6.28

class SwapController(Robot):
    def __init__(self):
        super().__init__()
        print("List of motors on this robot:")
        for i in range(self.getNumberOfDevices()):
            device = self.getDeviceByIndex(i)
            print(f"- {device.getName()} (Type {device.getNodeType()})")

        self.time_step = TIME_STEP

        # Initialize Lidar and Motors
        self.lidar = self.getDevice('rplidar')
        self.lidar.enable(self.time_step)
        self.lidar.enablePointCloud()

        self.left_motor = self.getDevice('left_wheel_joint')
        self.right_motor = self.getDevice('right_wheel_joint')
        self.left_motor.setPosition(float('inf'))
        self.right_motor.setPosition(float('inf'))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

        # Conflict detection settings
        self.threshold = 0.25  # meters
        self.angle_limit = math.radians(0.9)  # ±0.9° forward cone
        self.nb = self.lidar.getHorizontalResolution()
        self.fov = math.radians(self.lidar.getFov())

        # State flag
        self.in_conflict = False

    def run(self):
        while self.step(self.time_step) != -1:
            ranges = self.read_lidar_ranges()
            MIN_VALID_RANGE = 0.14
            ranges = [(a, r) for (a, r) in ranges if r > MIN_VALID_RANGE]

            valid_points = [(a, r) for (a, r) in ranges if r > 0]
            if valid_points:
                # Find the tuple with the minimum range
                closest_angle, closest_range = min(valid_points, key=lambda x: x[1])
                print(f"Closest detected obstacle: {closest_range:.3f} m at {math.degrees(closest_angle):.2f}°")
            else:
                print("No obstacles detected.")
            

            inflated = self.inflate_ranges(ranges)

            # Zone-based analysis
            center_zone = [r for a, r in ranges if abs(a) < math.radians(2.5)]
            diagonal_zone = [r for a, r in ranges if math.radians(5) <= abs(a) < math.radians(15)]
            side_zone = [r for a, r in ranges if math.radians(15) <= abs(a) < math.radians(30)]

            # Conflict detection logic
            center_blocked = sum(r < self.threshold for r in center_zone)
            diagonal_blocked = sum(r < self.threshold for r in diagonal_zone)

            self.in_conflict = center_blocked >= 2 or diagonal_blocked >= 6
            print(f"Blocked in center: {center_blocked}, diagonal: {diagonal_blocked}")

            if self.in_conflict:
                self.left_motor.setVelocity(0.0)
                self.right_motor.setVelocity(0.0)
                print("Conflict detected: robot stopped.")
            else:
                speed = 0.5 * MAX_SPEED
                self.left_motor.setVelocity(speed)
                self.right_motor.setVelocity(speed)
                print("No conflict, moving forward.")

    def read_lidar_ranges(self):
        distances = self.lidar.getRangeImage()
        filtered = []
        threshold_level = 0.05
        # Half-ellipse parameters
        a = self.threshold * 4.5  # forward range
        b = 0.17                # half robot width

        for i in range(self.nb):
            raw_angle = -self.fov / 2 + i * self.fov / self.nb
            angle = self.normalize_angle(raw_angle)
            r = distances[i]

            x = r * math.cos(angle)
            y = r * math.sin(angle)

            # if x >= 0 and (x/a)**2 + (y/b)**2 <= 1.0:
                # filtered.append((angle, r))
            weight = math.exp(- (y**2) / (2 * b**2)) * math.exp(- (x**2) / (2 * a**2))
            if x >= 0 and weight > threshold_level:
                filtered.append((angle, r))


        # xs = [r * math.cos(a) for a, r in filtered]
        # ys = [r * math.sin(a) for a, r in filtered]
        
        # plt.figure(figsize=(6, 6))
        # plt.scatter(xs, ys, c='red', label='Filtered Points')
        # plt.axis('equal')
        # plt.xlabel("x (m)")
        # plt.ylabel("y (m)")
        # plt.title("Filtered Lidar Measurements")
        # plt.legend()
        # plt.grid(True)
        # plt.show()
        
        return filtered

    def inflate_ranges(self, ranges):
        inflation = 0.1  # meters
        return [(a, max(0.0, r - inflation)) for a, r in ranges]

    def detect_conflicts(self, ranges, inflated):
        conflicts = []
        distances = []
        for (angle, r), (_, r_inf) in zip(ranges, inflated):
            if abs(angle) <= self.angle_limit and r <= self.threshold:
                conflicts.append(angle)
                distances.append(r)
        return conflicts, distances

    def normalize_angle(self, ang):
        while ang > math.pi:
            ang -= 2 * math.pi
        while ang < -math.pi:
            ang += 2 * math.pi
        return ang

if __name__ == "__main__":
    robot = SwapController()
    robot.run()