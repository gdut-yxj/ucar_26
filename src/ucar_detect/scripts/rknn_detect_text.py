#!/usr/bin/env python3
import os
os.environ["ROSCONSOLE_CONFIG_FILE"] = "/dev/null"

import rospy
import numpy as np
import cv2
import datetime as dt
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from rknnlite.api import RKNNLite


class YoloRKNNNode:
    def __init__(self):
        # 参数配置
        self.RKNN_MODEL = rospy.get_param('~rknn_model', '/home/iflytek/ucar_ws/src/ucar_detect/model/yolov5s_relu.rknn')
        self.OBJ_THRESH = 0.5
        self.NMS_THRESH = 0.45
        self.IMG_SIZE = 640
        self.CLASSES = ("watermelon", "red light", "coke", "milk", "pepper",
                        "tomato", "green light", "apple", "banana", "cake", "potato")

        rospy.init_node('yolov5_rknn_node', anonymous=True)
        self.bridge = CvBridge()

        self.rknn = RKNNLite()
        if self.rknn.load_rknn(self.RKNN_MODEL) != 0:
            rospy.logerr("Failed to load RKNN model")
            exit(1)
        if self.rknn.init_runtime(core_mask=RKNNLite.NPU_CORE_0_1_2) != 0:
            rospy.logerr("Failed to init RKNN runtime")
            exit(1)

        self.image_sub = rospy.Subscriber('/ucar_camera/image_raw', Image, self.image_callback, queue_size=1, buff_size=52428800)
        self.pub_result = rospy.Publisher('/yolov5_result/text', String, queue_size=10)
        self.pub_img = rospy.Publisher('/yolov5_result/image', Image, queue_size=1)

        rospy.loginfo("YOLOv5 RKNN Node started.")

    def letterbox(self, im, new_shape=(640, 640), color=(114, 114, 114)):
        shape = im.shape[:2]
        r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
        ratio = r, r
        new_unpad = int(round(shape[1] * r)), int(round(shape[0] * r))
        dw, dh = new_shape[1] - new_unpad[0], new_shape[0] - new_unpad[1]
        dw /= 2
        dh /= 2
        if shape[::-1] != new_unpad:
            im = cv2.resize(im, new_unpad, interpolation=cv2.INTER_LINEAR)
        top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
        left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
        im = cv2.copyMakeBorder(im, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
        return im, ratio, (dw, dh)

    def xywh2xyxy(self, x):
        y = np.copy(x)
        y[:, 0] = x[:, 0] - x[:, 2] / 2
        y[:, 1] = x[:, 1] - x[:, 3] / 2
        y[:, 2] = x[:, 0] + x[:, 2] / 2
        y[:, 3] = x[:, 1] + x[:, 3] / 2
        return y

    def nms_boxes(self, boxes, scores):
        x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
        areas = (x2 - x1) * (y2 - y1)
        order = scores.argsort()[::-1]
        keep = []
        while order.size > 0:
            i = order[0]
            keep.append(i)
            xx1 = np.maximum(x1[i], x1[order[1:]])
            yy1 = np.maximum(y1[i], y1[order[1:]])
            xx2 = np.minimum(x2[i], x2[order[1:]])
            yy2 = np.minimum(y2[i], y2[order[1:]])
            w = np.maximum(0.0, xx2 - xx1 + 1e-6)
            h = np.maximum(0.0, yy2 - yy1 + 1e-6)
            inter = w * h
            ovr = inter / (areas[i] + areas[order[1:]] - inter)
            inds = np.where(ovr <= self.NMS_THRESH)[0]
            order = order[inds + 1]
        return np.array(keep)

    def sigmoid(self, x):
        return 1 / (1 + np.exp(-x))

    def process(self, input, mask, anchors):
        anchors = [anchors[i] for i in mask]
        grid_h, grid_w = map(int, input.shape[0:2])
        box_confidence = input[..., 4:5]
        box_class_probs = input[..., 5:]
        box_xy = self.sigmoid(input[..., :2]) * 2 - 0.5
        col = np.tile(np.arange(0, grid_w), grid_w).reshape(-1, grid_w)
        row = np.tile(np.arange(0, grid_h).reshape(-1, 1), grid_h)
        col = col.reshape(grid_h, grid_w, 1, 1).repeat(3, axis=-2)
        row = row.reshape(grid_h, grid_w, 1, 1).repeat(3, axis=-2)
        grid = np.concatenate((col, row), axis=-1)
        box_xy += grid
        box_xy *= int(self.IMG_SIZE / grid_h)
        box_wh = np.power(self.sigmoid(input[..., 2:4]) * 2, 2) * anchors
        box = np.concatenate((box_xy, box_wh), axis=-1)
        return box, box_confidence, box_class_probs

    def filter_boxes(self, boxes, box_confidences, box_class_probs):
        boxes = boxes.reshape(-1, 4)
        box_confidences = box_confidences.reshape(-1)
        box_class_probs = box_class_probs.reshape(-1, box_class_probs.shape[-1])
        _box_pos = np.where(box_confidences >= self.OBJ_THRESH)
        boxes = boxes[_box_pos]
        box_confidences = box_confidences[_box_pos]
        box_class_probs = box_class_probs[_box_pos]
        class_max_score = np.max(box_class_probs, axis=-1)
        classes = np.argmax(box_class_probs, axis=-1)
        _class_pos = np.where(class_max_score >= self.OBJ_THRESH)
        boxes = boxes[_class_pos]
        classes = classes[_class_pos]
        scores = (class_max_score * box_confidences)[_class_pos]
        return boxes, classes, scores

    def yolov5_post_process(self, input_data):
        masks = [[0, 1, 2], [3, 4, 5], [6, 7, 8]]
        anchors = [[10, 13], [16, 30], [33, 23],
                   [30, 61], [62, 45], [59, 119],
                   [116, 90], [156, 198], [373, 326]]
        boxes, classes, scores = [], [], []
        for input, mask in zip(input_data, masks):
            b, c, s = self.process(input, mask, anchors)
            b, c, s = self.filter_boxes(b, c, s)
            boxes.append(b)
            classes.append(c)
            scores.append(s)
        if not boxes:
            return None, None, None
        boxes = self.xywh2xyxy(np.concatenate(boxes))
        classes = np.concatenate(classes)
        scores = np.concatenate(scores)
        nboxes, nclasses, nscores = [], [], []
        for c in set(classes):
            inds = np.where(classes == c)
            keep = self.nms_boxes(boxes[inds], scores[inds])
            nboxes.append(boxes[inds][keep])
            nclasses.append(classes[inds][keep])
            nscores.append(scores[inds][keep])
        return np.concatenate(nboxes), np.concatenate(nclasses), np.concatenate(nscores)

    def postprocess_outputs(self, outputs):
        input_data = []
        for out in outputs:
            out = out.reshape([3, -1] + list(out.shape[-2:]))
            out = np.transpose(out, (2, 3, 0, 1))
            input_data.append(out)
        return self.yolov5_post_process(input_data)

    def image_callback(self, msg):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            rospy.logerr(f"cv_bridge error: {e}")
            return

        img_letterbox, ratio, pad = self.letterbox(img, new_shape=(self.IMG_SIZE, self.IMG_SIZE))
        img_rgb = cv2.cvtColor(img_letterbox, cv2.COLOR_BGR2RGB)

        start = dt.datetime.utcnow()
        outputs = self.rknn.inference(inputs=[img_rgb])
        duration = (dt.datetime.utcnow() - start).total_seconds()
        fps = round(1.0 / duration) if duration > 0 else 0

        boxes, classes, scores = self.postprocess_outputs(outputs)
        result_str = f"FPS: {fps} | Objects: "

        if boxes is not None:
            for box, cls, score in zip(boxes, classes, scores):
                x1, y1, x2, y2 = map(int, box)
                label = self.CLASSES[cls]
                result_str += f"[{label}: {score:.2f}] "
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(img, label, (x1, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        self.pub_result.publish(result_str)
        try:
            self.pub_img.publish(self.bridge.cv2_to_imgmsg(img, encoding='bgr8'))
        except Exception as e:
            rospy.logerr(f"cv_bridge publish error: {e}")


if __name__ == '__main__':
    try:
        node = YoloRKNNNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
