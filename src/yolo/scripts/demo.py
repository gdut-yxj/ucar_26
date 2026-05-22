#! /usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
from std_msgs.msg import Int8
import sys
import time
sys.path.append("/ucar/gao/gao_ucar_ws/src/darknet")
import cv2
import numpy as np
import darknet

WIDTH = 1920
HEIGHT = 1080
FPS = 5

image_path = "/ucar/gao/gao_ucar_ws/src/yolo/img/origin.jpg"
save_img = "/ucar/gao/gao_ucar_ws/src/yolo/img/detect.jpg"

# config_file = '/ucar/gao/gao_ucar_ws/src/yolo/cfg/yolov4-tiny.cfg'
# data_file = '/ucar/gao/gao_ucar_ws/src/yolo/cfg/coco.data'
# weights = '/ucar/gao/gao_ucar_ws/src/yolo/cfg/yolov4-tiny.weights'
config_file = '/ucar/gao/gao_ucar_ws/src/yolo/cfg/xf_demo_yolo.cfg'
data_file = '/ucar/gao/gao_ucar_ws/src/yolo/cfg/xf_demo.data'
weights = '/ucar/gao/gao_ucar_ws/src/yolo/cfg/backup/0726/xf_demo_yolo_best.weights'
thresh = 0.75
gpu_id = 0



def bbox2point(bbox):
    x, y, w, h = bbox
    xmin = x - (w / 2)
    xmax = x + (w / 2)
    ymin = y - (h / 2)
    ymax = y + (h / 2)
    return (xmin, ymin, xmax, ymax)

def point2bbox(point):
    x1,y1,x2,y2 = point
    x = (x1+x2)/2
    y = (y1+y2)/2
    w = (x2-x1)
    h = (y2-y1)
    return (x,y,w,h)

def image_detection(image_or_path, network, class_names, class_colors, thresh):
    image = cv2.imread(image_or_path, -1)
    
    # 判断输入图像是否为3通道
    if len(image.shape) == 2:
        image = np.stack([image]*3, axis=-1)
    # image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    # 获取原始图像大小
    orig_h, orig_w = image.shape[:2]

    width = darknet.network_width(network)
    height = darknet.network_height(network)
    darknet_image = darknet.make_image(width, height, 3)

    image_rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    image_resized = cv2.resize(image_rgb, (width, height),
                               interpolation=cv2.INTER_LINEAR)

    darknet.copy_image_from_bytes(darknet_image, image_resized.tobytes())
    detections = darknet.detect_image(network, class_names, darknet_image, thresh=thresh)
    darknet.free_image(darknet_image)

    '''这里原始代码依旧是608*608,现在转换为原图大小'''
    new_detections = []
    for detection in detections:
        pred_label, pred_conf, (x, y, w, h) = detection
        new_x = x / width * orig_w
        new_y = y / height * orig_h
        new_w = w / width * orig_w
        new_h = h / height * orig_h
 
        # 可以约束一下
        (x1,y1,x2,y2) = bbox2point((new_x, new_y, new_w, new_h))
        x1 = x1 if x1 > 0 else 0
        x2 = x2 if x2 < orig_w else orig_w
        y1 = y1 if y1 > 0 else 0
        y2 = y2 if y2 < orig_h else orig_h
 
        (new_x, new_y, new_w, new_h) = point2bbox((x1,y1,x2,y2))
 
        new_detections.append((pred_label, pred_conf, (new_x, new_y, new_w, new_h)))
 
    image = darknet.draw_boxes(new_detections, image_rgb, class_colors)
    return cv2.cvtColor(image, cv2.COLOR_BGR2RGB), new_detections


def take_img_callback(msg):
    rospy.loginfo("take_img_callback recv: %s", msg.data)
    if msg.data == 1:
        prev_time1 = time.time()
        cap = cv2.VideoCapture(0)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, FPS)
        cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter.fourcc('M','J','P','G'))
        prev_time2 = time.time()
        ret, frame = cap.read()
        # frame = cv2.flip(frame, 1)
        prev_time3 = time.time()
        cv2.imwrite(image_path, frame)
        prev_time4 = time.time()
        cap.release()
        prev_time5 = time.time()

        print(image_path)
        
        draw_bbox_image, detections = image_detection(
            image_path, network, class_names, class_colors, thresh
        )
        take_time1 = (int)((time.time() - prev_time1)*1000)
        take_time2 = (int)((time.time() - prev_time2)*1000)
        take_time3 = (int)((time.time() - prev_time3)*1000)
        take_time4 = (int)((time.time() - prev_time4)*1000)
        take_time5 = (int)((time.time() - prev_time5)*1000)
        # 是否保存识别后的照片
        if save_img:
            cv2.imwrite(save_img, draw_bbox_image)
        print("--------------------------------------")
        print("take times: {} {} {} {} {}ms".format(take_time1, take_time2, take_time3, take_time4, take_time5))
        darknet.print_detections(detections, 1) # 1:ext_output
        list_detect = []
        for label, confidence, bbox in detections:
            #label信息：classname, confidence, left_x, top_y, width, height
            label = class_names.index(label)
            list_detect.append(label)
        print(list_detect)
        print("--------------------------------------")



if __name__ == "__main__":
    rospy.init_node("test")

    take_img_sub = rospy.Subscriber("take_img", Int8, take_img_callback, queue_size = 10)

    rospy.loginfo("load_networking......")
    darknet.set_gpu(gpu_id)
    network, class_names, class_colors = darknet.load_network(
        config_file,
        data_file,
        weights,
        batch_size=1
    )

    rospy.loginfo("real_time_detection Init success!!! ")

    rospy.spin()
    




