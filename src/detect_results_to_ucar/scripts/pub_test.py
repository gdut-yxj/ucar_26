#!/usr/bin/env python3
import rospy
from std_msgs.msg import String  # 导入标准字符串消息类型
from std_msgs.msg import Bool

def simple_publisher():
    # 初始化ROS节点，节点名为'simple_publisher'（必须唯一）
    rospy.init_node('simple_publisher', anonymous=True)
    
    # 创建发布者对象，发布到'chatter'话题，消息类型为String，队列大小10
    pub1 = rospy.Publisher('/gazebo/start_flag', Bool, queue_size=10)
    # pub2 = rospy.Publisher('/gazebo/finish_flag', Bool, queue_size=10)
    pub3 = rospy.Publisher('/gazebo/need_project_name', String, queue_size=10)
    
    # 设置发布频率（1Hz）
    rate = rospy.Rate(1)
    
    rospy.loginfo("Publisher node started, now publishing messages...")
    
    # 循环直到节点关闭
    while not rospy.is_shutdown():
        start_flag = True
        finish_flag = False
        target = "Dessert"
        
        # 发布消息
        pub1.publish(start_flag)
        # pub2.publish(finish_flag)
        pub3.publish(target)
        rospy.loginfo(f"Published: start={start_flag},target={target}")
        
        # 按照设定频率休眠
        rate.sleep()

if __name__ == '__main__':
    try:
        simple_publisher()
    except rospy.ROSInterruptException:
        pass