#!/usr/bin/env python
# -*- coding: utf-8 -*-
import sys
sys.path.append("/home/yu/2023xf/2023car/src/darknet")
import argparse
import os
import glob
import random
import time
import cv2
import numpy as np
import darknet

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

def convert2relative(image, bbox):
    """
    YOLO format use relative coordinates for annotation
    """
    x, y, w, h = bbox
    height, width, _ = image.shape
    return x/width, y/height, w/width, h/height

def save_annotations(name, image, detections, class_names):
    """
    Files saved with image_name.txt and relative coordinates
    """
    file_name = os.path.splitext(name)[0] + ".txt"
    with open(file_name, "w") as f:
        for label, confidence, bbox in detections:
            x, y, w, h = convert2relative(image, bbox)
            label = class_names.index(label)
            f.write("{} {:.4f} {:.4f} {:.4f} {:.4f} {:.4f}\n".format(label, x, y, w, h, float(confidence)))

def main():
    config_file = '../cfg/yolov4-tiny.cfg'
    data_file = '../cfg/coco.data'
    weights = '../cfg/yolov4-tiny.weights'
    thresh = 0.25
    gpu_id = 0
    image_name = '../img/dog.jpg'

    save_labels = False
    save_img = '' # 不保存就路径置空
    
    darknet.set_gpu(gpu_id)
    network, class_names, class_colors = darknet.load_network(
        config_file,
        data_file,
        weights,
        batch_size=1
    )
 
    print(image_name)
    prev_time = time.time()
    draw_bbox_image, detections = image_detection(
        image_name, network, class_names, class_colors, thresh
        )
    if save_img:
        cv2.imwrite(save_img, draw_bbox_image)
    if save_labels: # save_labels
        save_annotations(image_name, draw_bbox_image, detections, class_names)
    
    take_time = (int)((time.time() - prev_time)*1000);
    print("take times: {}ms".format(take_time))
    darknet.print_detections(detections, 1) # 1:ext_output

    list_B = []
    for label, confidence, bbox in detections:
        #label信息：classname, confidence, left_x, top_y, width, height
        label = class_names.index(label)
        list_B.append(label)
    print(list_B)
    
if __name__ == "__main__":
    main()
