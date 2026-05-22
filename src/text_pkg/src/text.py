import websocket
import json

def on_message(ws, message):
    data = json.loads(message)
    if "msg" in data:  # 修正条件判断
        imu_data = data["msg"]  # 提取IMU数据
        print(f"接收到 IMU 数据: x={imu_data['linear_acceleration']['x']}, "
              f"y={imu_data['linear_acceleration']['y']}, "
              f"z={imu_data['linear_acceleration']['z']}")

def on_error(ws, error):
    print(f"Websocket 错误: {error}")

def on_close(ws, close_status_code, close_msg):
    print("Websocket 已关闭")

def on_open(ws):  # 订阅话题
    subscribe_message = {
        "op": "subscribe",
        "topic": "/imu"  # 替换为需要的ROS话题
    }
    ws.send(json.dumps(subscribe_message))
    print("已订阅话题")

if __name__ == "__main__":  # 修正这里的主函数判断
    ws_url = "ws://192.168.3.132:9090" 
    websocket.enableTrace(False)
    ws = websocket.WebSocketApp(
        ws_url,
        on_open=on_open,
        on_message=on_message,
        on_error=on_error,
        on_close=on_close
    )
    ws.run_forever()  # 持续运行客户端