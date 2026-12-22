#!/usr/bin/env python

import rospy
from gtec_msgs.msg import Ranging
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32

from scipy.optimize import minimize
from scipy.optimize import least_squares
import numpy as np
import localization as lx
import random


from math import sqrt



class Multi_node:

    def __init__(self):

        self.ExponentialFilters = ExponentialFilter(0.2)
        self.MovingAverageFilterx = MovingAverageFilter(10)
        self.MovingAverageFiltery = MovingAverageFilter(10)
        self.MovingAverageFilterz = MovingAverageFilter(10)

        self.msg = Odometry()
        self.msgr = Float32()
        self.msgrf = Float32()

        rospy.init_node('listener', anonymous=True)
        rospy.Subscriber('/gtec/toa/ranging', Ranging, self.rangingCallback)
        self.pub = rospy.Publisher('odom_multi', Odometry, queue_size=1000)
        self.pub_nlos = rospy.Publisher('odom_multi_nlos', Odometry, queue_size=1000)
        self.pub_r = rospy.Publisher('/r', Float32, queue_size=100)
        self.pub_rf = rospy.Publisher('/rf', Float32, queue_size=100)
       
        # Positions of uwb_anchor0 to uwb_anchor3. Four anchors are enough for a 3D position.
        self.anchor_pos = [[5,0,5],[-5,0,4],[0,5,3],[0,-5,2]]
        self.anchor_pos_a = np.array(self.anchor_pos, dtype=float)
        # Latest range to each anchor in metres, 0 until the first message
        self.msg_ranging = [0] * len(self.anchor_pos)

        self.P=lx.Project(mode='3D',solver='LSE')
        self.P.add_anchor('anchore_A',(5,0,3))
        self.P.add_anchor('anchore_B',(-5,0,5))
        self.P.add_anchor('anchore_C',(0,5,5))
        self.P.add_anchor('anchore_D',(0,-5,1))
        self.t,self.label=self.P.add_target()

    def rangingCallback(self, msg):
            if 0 <= msg.anchorId < len(self.msg_ranging):
                self.msg_ranging[msg.anchorId] = msg.range/1000.0

    def main(self):

        rate = rospy.Rate(75)
        while not rospy.is_shutdown():
            # self.msg.pose.header.timestamp = rospy.get_rostime()
            

            self.t.add_measure('anchore_A',self.msg_ranging[0])
            self.t.add_measure('anchore_B',self.msg_ranging[1])
            self.t.add_measure('anchore_C',self.msg_ranging[2])
            self.t.add_measure('anchore_D',self.msg_ranging[3])


            if np.count_nonzero(self.msg_ranging) >= 4:
                
                rospy.loginfo(self.gps_solve(self.msg_ranging, list(self.anchor_pos_a)))
                self.msg.header.stamp = rospy.Time.now()
                self.msg.header.frame_id = "map"
                self.msg.child_frame_id = "odom"
                self.msg.pose.pose.position.z = self.MovingAverageFilterz.start(self.loc1()[2])
                self.msg.pose.pose.position.x = self.MovingAverageFilterx.start(self.loc1()[0])
                self.msg.pose.pose.position.y = self.MovingAverageFiltery.start(self.loc1()[1])


                # Filter testing only
                # self.msgr = self.msg.pose.pose.position.z
                # self.msgrf = self.MovingAverageFilterx.start(self.msgr)
                # self.pub_r.publish(self.msgr)
                # self.pub_rf.publish(self.msgrf) 

                self.pub.publish(self.msg)
                self.msg.pose.pose.position.z = self.loc1()[2] + (random.random()*0.2-0.1)
                self.msg.pose.pose.position.x = self.loc1()[0] + (random.random()*0.2-0.1)
                self.msg.pose.pose.position.y = self.loc1()[1] + (random.random()*0.2-0.1)
                self.pub_nlos.publish(self.msg)
            
            

            rate.sleep()

    def true_range_mult(self):

        pos = [0,0,0]

        u = self.anchor_pos[1][0] - self.anchor_pos[0][0]

        pos[0] = ((self.msg_ranging[0]**2 - self.msg_ranging[1]**2 + u**2)/2*u )
        pos[1] = (self.msg_ranging[0]**2 - self.msg_ranging[2]**2 + self.anchor_pos[2][0]**2 + self.anchor_pos[2][1]**2 - 2*self.anchor_pos[2][0]*pos[0])/2*self.anchor_pos[2][1]
        pos[2] = abs(sqrt(abs(self.msg_ranging[0]**2 - pos[0]**2 - pos[1]**2)))
        pos[2] -= 5

        return pos

    def gps_solve(self, distances_to_station, stations_coordinates):
        def error(x, c, r):
            return sum([(np.linalg.norm(x - c[i]) - r[i]) ** 2 for i in range(len(c))])

        l = len(stations_coordinates)
        S = sum(distances_to_station)
        # compute weight vector for initial guess
        W = [((l - 1) * S) / (S - w) for w in distances_to_station]
        # get initial guess of point location
        x0 = sum([W[i] * stations_coordinates[i] for i in range(l)])
        # optimize distance from signal origin to border of spheres
        return minimize(error, x0, args=(stations_coordinates, distances_to_station), method='Nelder-Mead').x

    def loc1(self):
        """Linear least-squares position from every anchor that has reported a range.

        Subtracting the sphere equation of the first anchor from the others gives
        2 (p_i - p_0) . x = r_0^2 - r_i^2 + |p_i|^2 - |p_0|^2
        """
        ranges = np.array(self.msg_ranging, dtype=float)
        seen = ranges > 0
        p, r = self.anchor_pos_a[seen], ranges[seen]
        k = (p**2).sum(axis=1)

        A = 2 * (p[1:] - p[0])
        b = r[0]**2 - r[1:]**2 + k[1:] - k[0]
        return np.linalg.lstsq(A, b, rcond=None)[0]

    def trilaterate_3d(self,anchor_positions,distances):
        def residual(point, anchor_positions, distances):
            return [np.linalg.norm(point - anchor) - distance for anchor, distance in zip(anchor_positions, distances)]

        # Initial guess for the tag position (you might want to improve this based on your application)
        initial_guess = np.mean(anchor_positions, axis=0)

        # Use least squares optimization to find the tag position
        result = least_squares(residual, initial_guess, args=(anchor_positions, distances))

        tag_position = result.x
        return tag_position

class MovingAverageFilter:
    
    def __init__(self, MAF_level=4):
        self.MAF_level = MAF_level
        self.data = [0 for i in range(MAF_level)]
        print(self.data)

    def start(self, newData):
        self.data.pop()
        self.data.insert(0, newData)
        return (sum(self.data)/len(self.data))

class ExponentialFilter:
    
    def __init__(self, alpha=0.2):
        self.oldData = 0
        self.alpha = alpha

    def start(self, newData):
        result = self.alpha*newData + (1-self.alpha) * self.oldData
        self.oldData = result
        return result


    

if __name__ == '__main__':
    try:
        node = Multi_node()
        node.main()
    except rospy.ROSInterruptException:
        pass




