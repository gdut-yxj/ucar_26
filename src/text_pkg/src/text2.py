#!/usr/bin/env python3
import websocket
import json
import rospy
import threading
from time import sleep

# 初始化ROS节点（必须在主线程）
rospy.init_node('gazebo_param_bridge', anonymous=True)

# 全局变量存储最新数据（可选，仅用于本地缓存）
global_data = {
    "start_flag": None,
    "need_project_name": None,
    "finish_flag": None
}
data_lock = threading.Lock()  # 线程锁

def on_message(ws, message):
    try:
        data = json.loads(message)
        # 仅处理/gazebo话题数据
        if data.get("topic") == "/gazebo" and "msg" in data:
            msg = data["msg"]
            
            # 更新全局变量
            with data_lock:
                if "start_flag" in msg:
                    global_data["start_flag"] = msg["start_flag"]
                if "need_project_name" in msg:
                    global_data["need_project_name"] = msg["need_project_name"]
                if "finish_flag" in msg:
                    global_data["finish_flag"] = msg["finish_flag"]
            
            # 将数据写入ROS参数服务器
            try:
                if "start_flag" in msg:
                    rospy.set_param("/gazebo/start_flag", msg["start_flag"])
                if "need_project_name" in msg:
                    rospy.set_param("/gazebo/need_project_name", msg["need_project_name"])
                if "finish_flag" in msg:
                    rospy.set_param("/gazebo/finish_flag", msg["finish_flag"])
                if "get_project_name" in msg:
                    rospy.set_param("gazebo/get_project_name",msg["get_project_name"])    
                print("参数已更新到ROS服务器")
            except Exception as e:
                print(f"参数写入失败: {str(e)}")

    except Exception as e:
        print(f"消息解析异常: {str(e)}")

def on_error(ws, error):
    print(f"WebSocket错误: {error}")

def on_close(ws, close_status_code, close_msg):
    print("WebSocket连接关闭")

def on_open(ws):
    # 订阅/gazebo话题
    subscribe_msg = {
        "op": "subscribe",
        "topic": "/gazebo",
        "type": "ucar_msgs/Gazebo"
    }
    ws.send(json.dumps(subscribe_msg))
    print("已订阅/gazebo话题")

if __name__ == "__main__":
    # 配置WebSocket
    ws_url = "ws://192.168.3.248:9090"
    websocket.enableTrace(False)  # 关闭详细日志
    
    # 启动WebSocket线程
    ws = websocket.WebSocketApp(
        ws_url,
        on_open=on_open,
        on_message=on_message,
        on_error=on_error,
        on_close=on_close
    )
    wst = threading.Thread(target=ws.run_forever)
    wst.daemon = True
    wst.start()

    # 保持主线程活跃
    try:
        while True:
            sleep(1)
    except KeyboardInterrupt:
        print("用户终止程序")