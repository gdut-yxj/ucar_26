#!/usr/bin/env python3
import json
import rospy
from std_msgs.msg import String
from std_msgs.msg import Bool
from std_msgs.msg import Int32

class detect_to_ucar:
    def __init__(self):
        rospy.init_node('real_vehicle_listener')

        self.name_pub = rospy.Publisher('/gazebo/name', String, queue_size=10)
        self.price_pub = rospy.Publisher('/gazebo/price', Int32, queue_size=10)
        self.room_id_pub = rospy.Publisher('/gazebo/room_id', Int32, queue_size=10)
        self.finish_flag_pub = rospy.Publisher('/gazebo/finish_flag', Bool, queue_size=10)

        self.class_name = ""
        self.price = 0
        self.room = 0
        self.finish_flag = False      

        rospy.Subscriber("/sim/detection_results", String, self.detection_callback)

    def detection_callback(self, msg):
        data_json = json.loads(msg.data)  # 解析JSON字符串
        self.class_name = data_json['class']
        self.price = data_json['price']
        self.room = data_json['room']
        self.finish_flag = data_json['finish_flag']

        self.detection_pub()

    def detection_pub(self):
        self.name_pub.publish(self.class_name)
        self.price_pub.publish(self.price)
        self.room_id_pub.publish(self.room)
        self.finish_flag_pub.publish(self.finish_flag)

        print(f"Detected {self.class_name} with price= {self.price} at room={self.room} finish={self.finish_flag}")

if __name__ == '__main__':
    try:
        node = detect_to_ucar()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    

