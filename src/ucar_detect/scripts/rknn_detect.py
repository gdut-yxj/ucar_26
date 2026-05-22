import rospy
import numpy as np
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from rknnlite.api import RKNNLite
from std_msgs.msg import Header
import logging

IMG_SIZE = 640
OBJ_THRESH = 0.5
NMS_THRESH = 0.45
CLASSES = ("watermelon", "red light", "coke", "milk", "pepper",
           "tomato", "green light", "apple", "banana", "cake", "potato")

class YoloRKNNNode:
    def __init__(self):
        # 修复ROS日志级别
        logging._nameToLevel = {
            'CRITICAL': 50,
            'ERROR': 40,
            'WARNING': 30,
            'INFO': 20,
            'DEBUG': 10,
            'NOTSET': 0
        }
        logging._levelToName = {v: k for k, v in logging._nameToLevel.items()}
        logging.getLevelName = self._getLevelName

        rospy.init_node('yolov5_rknn_node', anonymous=True)
        self.bridge = CvBridge()

        self.rknn = RKNNLite()
        rknn_model_path = rospy.get_param('~rknn_model', '/home/iflytek/ucar_ws/src/ucar_detect/model/yolov5s_relu.rknn')

        if self.rknn.load_rknn(rknn_model_path) != 0:
            rospy.logerr("Failed to load RKNN model")
            exit(1)
        rospy.loginfo("RKNN model loaded")

        if self.rknn.init_runtime(core_mask=RKNNLite.NPU_CORE_0_1_2) != 0:
            rospy.logerr("Failed to init RKNN runtime")
            exit(1)
        rospy.loginfo("RKNN runtime initialized")

        # 创建测试输入以获取输出形状
        test_img = np.zeros((IMG_SIZE, IMG_SIZE, 3), dtype=np.uint8)
        test_outputs = self.rknn.inference(inputs=[test_img], data_format="nhwc")
        
        # 存储输出信息
        self.output_shapes = []
        self.output_mem = []
        self.output_dtypes = []
        
        # 记录输出信息并创建显式内存
        rospy.loginfo("Output shapes:")
        for i, output in enumerate(test_outputs):
            shape = output.shape
            dtype = output.dtype
            dtype_size = np.dtype(dtype).itemsize
            
            # 计算所需内存大小
            size = np.prod(shape) * dtype_size
            # 增加10%的padding以确保内存充足
            padded_size = int(size * 1.1)
            
            rospy.loginfo(f"  Output {i}: shape={shape}, dtype={dtype}, required size={size} bytes, allocated={padded_size} bytes")
            
            # 创建显式内存
            mem = self.rknn.create_memory(size=padded_size)
            
            self.output_shapes.append(shape)
            self.output_dtypes.append(dtype)
            self.output_mem.append(mem)
        
        rospy.loginfo(f"Created {len(self.output_mem)} explicit memory buffers")

        self.image_sub = rospy.Subscriber("/ucar_camera/image_raw", Image, self.image_callback, queue_size=1)
        rospy.loginfo("Subscribed to /ucar_camera/image_raw")

        self.image_pub = rospy.Publisher("/yolov5_result/image", Image, queue_size=1)
        rospy.loginfo("Publishing to /yolov5_result/image")
        
        # 添加资源清理
        rospy.on_shutdown(self.cleanup)

    def cleanup(self):
        rospy.loginfo("Cleaning up RKNN resources...")
        # 释放显式内存
        for mem in self.output_mem:
            self.rknn.release_memory(mem)
        # 释放RKNN运行时
        self.rknn.release()
        rospy.loginfo("RKNN resources released")

    def letterbox(self, im, new_shape=(640, 640), color=(0, 0, 0)):
        shape = im.shape[:2]  # current shape [height, width]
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
            w = np.maximum(0.0, xx2 - xx1)
            h = np.maximum(0.0, yy2 - yy1)
            inter = w * h
            ovr = inter / (areas[i] + areas[order[1:]] - inter)
            inds = np.where(ovr <= NMS_THRESH)[0]
            order = order[inds + 1]
        return keep

    def yolov5_post_process(self, input_data):
        masks = [[0, 1, 2], [3, 4, 5], [6, 7, 8]]
        anchors = [[10, 13], [16, 30], [33, 23],
                   [30, 61], [62, 45], [59, 119],
                   [116, 90], [156, 198], [373, 326]]

        def sigmoid(x):
            return 1 / (1 + np.exp(-x))

        def process(input, mask, anchors):
            anchors = [anchors[i] for i in mask]
            grid_h, grid_w = input.shape[0:2]
            box_confidence = input[..., 4:5]
            box_class_probs = input[..., 5:5+len(CLASSES)]
            box_xy = input[..., :2] * 2 - 0.5
            col = np.tile(np.arange(0, grid_w), grid_w).reshape(-1, grid_w)
            row = np.tile(np.arange(0, grid_h).reshape(-1, 1), grid_h)
            col = col.reshape(grid_h, grid_w, 1, 1).repeat(3, axis=-2)
            row = row.reshape(grid_h, grid_w, 1, 1).repeat(3, axis=-2)
            grid = np.concatenate((col, row), axis=-1)
            box_xy += grid
            box_xy *= int(IMG_SIZE / grid_h)
            box_wh = np.square(input[..., 2:4] * 2)
            box_wh = box_wh * anchors
            box = np.concatenate((box_xy, box_wh), axis=-1)
            return box, box_confidence, box_class_probs

        def filter_boxes(boxes, box_confidences, box_class_probs):
            boxes = boxes.reshape(-1, 4)
            box_confidences = box_confidences.reshape(-1)
            box_class_probs = box_class_probs.reshape(-1, box_class_probs.shape[-1])
            _box_pos = np.where(box_confidences >= OBJ_THRESH)
            boxes = boxes[_box_pos]
            box_confidences = box_confidences[_box_pos]
            box_class_probs = box_class_probs[_box_pos]
            class_max_score = np.max(box_class_probs, axis=-1)
            classes = np.argmax(box_class_probs, axis=-1)
            _class_pos = np.where(class_max_score >= OBJ_THRESH)
            boxes = boxes[_class_pos]
            classes = classes[_class_pos]
            scores = (class_max_score * box_confidences)[_class_pos]
            return boxes, classes, scores

        boxes, classes, scores = [], [], []
        for input, mask in zip(input_data, masks):
            b, c, s = process(input, mask, anchors)
            b, c, s = filter_boxes(b, c, s)
            boxes.append(b)
            classes.append(c)
            scores.append(s)

        if not classes:
            return None, None, None

        boxes = np.concatenate(boxes)
        boxes = self.xywh2xyxy(boxes)
        classes = np.concatenate(classes)
        scores = np.concatenate(scores)

        nboxes, nclasses, nscores = [], [], []
        for c in set(classes):
            inds = np.where(classes == c)
            b = boxes[inds]
            s = scores[inds]
            keep = self.nms_boxes(b, s)
            nboxes.append(b[keep])
            nclasses.append(classes[inds][keep])
            nscores.append(s[keep])
        rospy.logdebug(f"Filter boxes: total {boxes.shape[0]}")
        if not nboxes or all(len(b) == 0 for b in nboxes):
            return None, None, None
        return np.concatenate(nboxes), np.concatenate(nclasses), np.concatenate(nscores)

    def image_callback(self, msg):
        try:
            # 转换ROS图像消息为OpenCV格式
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
            # 图像预处理
            img_letterbox, ratio, pad = self.letterbox(img, new_shape=(IMG_SIZE, IMG_SIZE))
            img_rgb = cv2.cvtColor(img_letterbox, cv2.COLOR_BGR2RGB)
            
            # 使用显式内存进行推理
            self.rknn.inference(inputs=[img_rgb], outputs=self.output_mem, data_format="nhwc")
            
            # 从显式内存获取输出数据
            outputs = []
            for i, mem in enumerate(self.output_mem):
                # 从内存对象创建numpy数组
                np_array = np.frombuffer(mem, dtype=self.output_dtypes[i])
                # 重塑为原始形状
                outputs.append(np_array.reshape(self.output_shapes[i]))
            
            # 打印输出信息用于调试
            for i, output in enumerate(outputs):
                rospy.logdebug(f"output[{i}] shape: {output.shape}, min={output.min()}, max={output.max()}")
            
            # 后处理
            input_data = [np.transpose(outputs[i].reshape([3, -1] + list(outputs[i].shape[-2:])), (2, 3, 0, 1)) for i in range(3)]
            boxes, classes, scores = self.yolov5_post_process(input_data)
            
            # 绘制检测结果
            if boxes is not None:
                boxes -= np.array([pad[0], pad[1], pad[0], pad[1]])
                boxes /= ratio[0]
                boxes = boxes.astype(np.int32)
                
                for box, cls, score in zip(boxes, classes, scores):
                    # 确保分数大于阈值
                    if score < OBJ_THRESH:
                        continue
                    
                    x1, y1, x2, y2 = box
                    # 确保坐标有效
                    if x1 < 0: x1 = 0
                    if y1 < 0: y1 = 0
                    if x2 > img.shape[1]: x2 = img.shape[1] - 1
                    if y2 > img.shape[0]: y2 = img.shape[0] - 1
                    
                    # 绘制边界框和标签
                    cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    cv2.putText(img, f'{CLASSES[int(cls)]} {score:.2f}', (x1, y1 - 5), 
                               cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
            
            # 发布结果图像
            img_msg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
            img_msg.header = msg.header
            self.image_pub.publish(img_msg)
            
        except Exception as e:
            rospy.logerr(f"Error in image callback: {str(e)}")

    def _getLevelName(self, level):
        if isinstance(level, int):
            return logging._levelToName.get(level, f'Level {level}')
        if isinstance(level, str):
            return level
        raise TypeError(f"Level not an integer or a string: {level!r}")

if __name__ == '__main__':
    try:
        node = YoloRKNNNode()
        rospy.loginfo("YOLOv5 RKNN detector node started")
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
