#!/usr/bin/env python3
import rospy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker

# Grid map
grid = [
    [0,0,0,0,0],
    [1,1,0,1,0],
    [0,0,0,1,0],
    [0,1,0,0,0],
    [0,0,0,1,0]
]
start = (0, 0)
goal = (4, 4)

# A* Path Planning
def astar(grid, start, end):
    open_set = [start]
    came_from = {}
    g_score = {start: 0}
    f_score = {start: abs(start[0]-end[0]) + abs(start[1]-end[1])}
    
    while open_set:
        current = min(open_set, key=lambda pos: f_score.get(pos, float('inf')))
        if current == end:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            return [start] + path[::-1]
        
        open_set.remove(current)
        for dx, dy in [(-1,0),(1,0),(0,-1),(0,1)]:
            neighbor = (current[0]+dx, current[1]+dy)
            if 0 <= neighbor[0] < len(grid) and 0 <= neighbor[1] < len(grid[0]) and grid[neighbor[0]][neighbor[1]] == 0:
                tentative_g = g_score[current] + 1
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = tentative_g + abs(neighbor[0]-end[0]) + abs(neighbor[1]-end[1])
                    if neighbor not in open_set:
                        open_set.append(neighbor)
    return None

class AStarVisualizer:
    def __init__(self):
        rospy.init_node('astar_path_visualizer', anonymous=True)
        self.path_pub = rospy.Publisher('/path', Path, queue_size=10)
        self.robot_pub = rospy.Publisher('/robot_marker', Marker, queue_size=10)
        self.env_pub = rospy.Publisher('/env_marker', Marker, queue_size=10)
        self.path = astar(grid, start, goal)
        self.step = 0

    def publish_environment(self):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = rospy.Time.now()
        marker.ns = "trees"
        marker.id = 1
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD
        marker.scale.x = 1.0
        marker.scale.y = 1.0
        marker.scale.z = 1.0
        marker.color.r = 0.0
        marker.color.g = 0.5
        marker.color.b = 0.0
        marker.color.a = 1.0

        for i in range(len(grid)):
            for j in range(len(grid[0])):
                if grid[i][j] == 1:
                    p = Point()
                    p.x = j
                    p.y = -i
                    p.z = 0.5
                    marker.points.append(p)

        self.env_pub.publish(marker)

    def show_path(self):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = rospy.Time.now()
        for (x, y) in self.path:
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = rospy.Time.now()
            pose.pose.position.x = y
            pose.pose.position.y = -x
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def move_robot(self):
        if not self.path or self.step >= len(self.path):
            rospy.loginfo("Robot reached goal!")
            return
        
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = rospy.Time.now()
        marker.type = Marker.SPHERE
        marker.id = 0
        marker.action = Marker.ADD
        marker.pose.position.x = self.path[self.step][1]
        marker.pose.position.y = -self.path[self.step][0]
        marker.pose.position.z = 0.5
        marker.scale.x = marker.scale.y = marker.scale.z = 0.8
        marker.color.r, marker.color.g, marker.color.b = 1, 0, 0
        marker.color.a = 1.0
        marker.lifetime = rospy.Duration()
        self.robot_pub.publish(marker)

        self.step += 1

    def run(self):
        rate = rospy.Rate(1)
        while not rospy.is_shutdown():
            self.publish_environment()
            self.show_path()
            self.move_robot()
            rate.sleep()

if __name__ == '__main__':
    try:
        visualizer = AStarVisualizer()
        visualizer.run()
    except rospy.ROSInterruptException:
        pass
