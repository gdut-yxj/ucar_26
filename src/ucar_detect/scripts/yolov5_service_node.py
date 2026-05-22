#!/usr/bin/env python3
import rospy
import torch
import numpy as np
import cv2
import sys
sys.path.append('/home/iflytek/yolov5-master')

from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from ucar_msgs.srv import yolov5_infer, yolov5_inferResponse

from models.common import DetectMultiBackend
from utils.general import non_max_suppression, scale_boxes
from utils.augmentations import letterbox
from utils.torch_utils import select_device

class Yolov5ServiceNode:
    def __init__(self):
        rospy.init_node('yolov5_service_node')
        self.bridge = CvBridge()
        self.latest_image = None  # 缓存图像

        # 参数
        self.camera_topic = rospy.get_param("~cam_topic_name", "/ucar_camera/image_raw")
        weights = rospy.get_param("~weights", "/home/iflytek/ucar_ws/src/ucar_detect/model/best.pt")

        # 模型加载
        device = select_device('')
        self.model = DetectMultiBackend(weights, device=device)
        self.imgsz = (640, 640)
        self.names = self.model.names
        self.device = device
        self.model.warmup(imgsz=(1, 3, *self.imgsz))

        # 图像订阅
        rospy.Subscriber(self.camera_topic, Image, self.image_callback)

        # 服务注册
        self.service = rospy.Service("yolov5_infer", yolov5_infer, self.handle_inference)
        rospy.loginfo("YOLOv5 ROS服务已启动，等待请求...")

    def image_callback(self, msg):
        self.latest_image = msg

    def handle_inference(self, req):
        response = yolov5_inferResponse()
        response.success = False
        if self.latest_image is None:
            rospy.logwarn("未收到图像，跳过推理。")
            return yolov5_inferResponse([], [], [],False)

        try:
            # 转换为OpenCV图像
            img = self.bridge.imgmsg_to_cv2(self.latest_image, desired_encoding='bgr8')
            im0 = img.copy()
            im = letterbox(im0, self.imgsz, stride=32, auto=True)[0]
            im = im.transpose((2, 0, 1))[::-1]  # BGR to RGB, HWC to CHW
            im = np.ascontiguousarray(im)

            im_tensor = torch.from_numpy(im).to(self.device)
            im_tensor = im_tensor.float() / 255.0
            if len(im_tensor.shape) == 3:
                im_tensor = im_tensor[None]

            pred = self.model(im_tensor)
            pred = non_max_suppression(pred, 0.25, 0.45, classes=None, agnostic=False)

            class_ids = []
            confidences = []
            boxes = []

            for det in pred:
                if len(det):
                    det[:, :4] = scale_boxes(im_tensor.shape[2:], det[:, :4], im0.shape).round()
                    for *xyxy, conf, cls in det:
                        class_ids.append(int(cls.item()))
                        confidences.append(float(conf.item()))
                        boxes.extend([float(v.item()) for v in xyxy])
            response.success = True
            response.class_ids = class_ids
            response.confidences = confidences
            response.boxes = boxes
            
            return response
        except Exception as e:
            rospy.logerr(f"推理出错：{e}")
            return yolov5_inferResponse([], [], [])

if __name__ == "__main__":
    Yolov5ServiceNode()
    rospy.spin()
