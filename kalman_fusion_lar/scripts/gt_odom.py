#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gt_odom.py
----------
Gera o ground truth /gt/odom a partir do Gazebo.

No ambiente do LaR/UFBA o /gt/odom NAO e publicado nativamente: este no le
/gazebo/model_states, encontra o modelo do Husky e republica a pose (e o twist)
verdadeiros como nav_msgs/Odometry. Usado APENAS para avaliacao, nunca como
entrada do filtro.

Parametros (~privados):
  model_name      nome do modelo no Gazebo   (default 'husky')
  topic           topico de saida            (default '/gt/odom')
  frame_id        frame do mundo             (default 'world')
  child_frame_id  frame do corpo             (default 'base_link')
  rate            frequencia de publicacao   (default 50 Hz)
"""
import rospy
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry


class GtOdom(object):
    def __init__(self):
        self.model = rospy.get_param('~model_name', 'husky')
        self.topic = rospy.get_param('~topic', '/gt/odom')
        self.frame = rospy.get_param('~frame_id', 'world')
        self.child = rospy.get_param('~child_frame_id', 'base_link')
        rate = float(rospy.get_param('~rate', 50.0))

        self.latest = None
        self.warned = False
        self.pub = rospy.Publisher(self.topic, Odometry, queue_size=10)
        rospy.Subscriber('/gazebo/model_states', ModelStates,
                         self.cb, queue_size=1)
        rospy.Timer(rospy.Duration(1.0 / rate), self.publish)
        rospy.loginfo("[gt_odom] publicando pose verdadeira de '%s' em %s (%.0f Hz)",
                      self.model, self.topic, rate)

    def cb(self, msg):
        try:
            i = msg.name.index(self.model)
        except ValueError:
            if not self.warned:
                rospy.logwarn("[gt_odom] modelo '%s' nao encontrado em "
                              "/gazebo/model_states. Modelos: %s",
                              self.model, msg.name)
                self.warned = True
            self.latest = None
            return
        self.latest = (msg.pose[i], msg.twist[i])

    def publish(self, _evt):
        if self.latest is None:
            return
        pose, twist = self.latest
        od = Odometry()
        od.header.stamp = rospy.Time.now()
        od.header.frame_id = self.frame
        od.child_frame_id = self.child
        od.pose.pose = pose
        od.twist.twist = twist
        self.pub.publish(od)


if __name__ == '__main__':
    rospy.init_node('gt_odom')
    GtOdom()
    rospy.spin()
