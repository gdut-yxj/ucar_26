#!/usr/bin/env python3
import rospy
import json
import threading
import asyncio
import websockets
import queue
import ucar_msgs
from std_msgs.msg import String, Bool

class WebSocketBridge:
    
    def __init__(self, host, port=9090):
        self.host = host  # 仿真端IP地址
        self.port = port
        self.connected = False
        self.message_queue = queue.Queue(maxsize=10)  # 小队列即可
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run_async_loop, daemon=True)
        self.thread.start()
        rospy.loginfo(f"WebSocket Bridge connecting to {host}:{port}")
        
    def _run_async_loop(self):
        """在新线程中运行异步事件循环"""
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        loop.run_until_complete(self._websocket_handler())
        
    async def _websocket_handler(self):
        """WebSocket连接主处理循环"""
        while not self.stop_event.is_set():
            try:
                async with websockets.connect(f"ws://{self.host}:{self.port}") as ws:
                    self.connected = True
                    rospy.loginfo("Connected to simulation via WebSocket")
                    
                    # 发送队列中的消息
                    while not self.stop_event.is_set():
                        try:
                            msg = self.message_queue.get_nowait()
                            await ws.send(json.dumps(msg))
                        except queue.Empty:
                            await asyncio.sleep(0.1)  # 短暂等待
            except Exception as e:
                self.connected = False
                rospy.logwarn(f"Connection error: {str(e)}. Retrying in 1 seconds...")
                await asyncio.sleep(1)
    
    def send_data(self, start_flag, target_name):
        
        if not self.connected:
            rospy.logwarn_once("Not connected to simulation, skipping send")
            return
            
        data = {
            "start_flag": start_flag,
            # "finish_flag": finishi_flag,
            "target_name": target_name
        }
        
        msg = {
            "op": "publish",
            "topic": "/ucar/data_",
            "msg": {
                "data": json.dumps(data)  # 打包为JSON字符串
            }
        }
        
        try:
            self.message_queue.put_nowait(msg)
            rospy.logdebug(f"Sent data: {data}")
        except queue.Full:
            rospy.logwarn_once("Message queue full, dropping data")
    
    def close(self):
        """关闭连接"""
        self.stop_event.set()
        if self.thread.is_alive():
            self.thread.join(timeout=1.0)
        rospy.loginfo("WebSocket Bridge closed")

class RealVehicleNode:
    def __init__(self):
        rospy.init_node('real_vehicle_node')
        
        # 初始化存储三个主题的数据
        self.start_flag_value = False   # 默认值
        # self.finish_flag_value = False  # 默认值
        self.target_name_value = ""     # 默认值
        
        # 标记哪些数据已接收过（避免初始值污染）
        self.start_flag_received = False
        # self.finish_flag_received = False
        self.target_name_received = False
        
        # 获取参数：仿真端IP地址
        # sim_ip = rospy.get_param('~sim_ip', '192.168.3.6')
        sim_ip = rospy.get_param('~sim_ip', '192.168.3.8')
        self.bridge = WebSocketBridge(host=sim_ip)
        
        # 订阅实车的消息
        rospy.Subscriber("/gazebo/start_flag", Bool, self.start_flag_callback)
        # rospy.Subscriber("/gazebo/finish_flag", Bool, self.finish_flag_callback) 
        rospy.Subscriber("/gazebo/need_project_name", String, self.need_project_name_callback)     
        
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo("Real vehicle node started (simplified)")

    def start_flag_callback(self, msg):
        """处理start_flag主题的回调"""
        self.start_flag_value = msg.data
        self.start_flag_received = True
        rospy.loginfo(f"Received start_flag: {self.start_flag_value}")
        self.send_aggregated_data()

    # def finish_flag_callback(self, msg):
    #     """处理finish_flag主题的回调"""
    #     self.finish_flag_value = msg.data
    #     self.finish_flag_received = True
    #     rospy.loginfo(f"Received finish_flag: {self.finish_flag_value}")
    #     self.send_aggregated_data()

    def need_project_name_callback(self, msg):
        """处理need_project_name主题的回调"""
        self.target_name_value = msg.data
        self.target_name_received = True
        rospy.loginfo(f"Received target_name: {self.target_name_value}")
        self.send_aggregated_data()

    def send_aggregated_data(self):
        """汇总三个数据并发送"""
        # 使用最新值（如果尚未接收到任何值，则使用默认值）
        start_flag = self.start_flag_value
        # finish_flag = self.finish_flag_value
        target_name = self.target_name_value
        
        # 发送汇总数据
        self.bridge.send_data(start_flag, target_name)
        rospy.loginfo(f"Sent aggregated data: start={start_flag}, target={target_name}")

    def shutdown(self):
        """节点关闭时的清理工作"""
        self.bridge.close()
        rospy.loginfo("Real vehicle node shutdown")
        
if __name__ == '__main__':
    try:
        node = RealVehicleNode()
        node.send_aggregated_data()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass