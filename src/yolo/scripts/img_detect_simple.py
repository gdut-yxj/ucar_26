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

def image_detection(image_or_path, network, class_names, class_colors, thresh):
    # Darknet doesn't accept numpy images.
    # Create one with image we reuse for each detect
    width = darknet.network_width(network)
    height = darknet.network_height(network)
    darknet_image = darknet.make_image(width, height, 3)

    # if type(image_or_path) == "str":
    #     image = cv2.imread(image_or_path)
    # else:
    #     image = image_or_path
    image = cv2.imread(image_or_path)
    image_rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    image_resized = cv2.resize(image_rgb, (width, height),
                               interpolation=cv2.INTER_LINEAR)

    darknet.copy_image_from_bytes(darknet_image, image_resized.tobytes())
    detections = darknet.detect_image(network, class_names, darknet_image, thresh=thresh)
    darknet.free_image(darknet_image)
    image = darknet.draw_boxes(detections, image_resized, class_colors)
    return cv2.cvtColor(image, cv2.COLOR_BGR2RGB), detections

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
    
    darknet.set_gpu(gpu_id)
    network, class_names, class_colors = darknet.load_network(
        config_file,
        data_file,
        weights,
        batch_size=1
    )
 
    print(image_name)
    prev_time = time.time()
    image, detections = image_detection(
        image_name, network, class_names, class_colors, thresh
        )
    if False: # save_labels
        save_annotations(image_name, image, detections, class_names)
    darknet.print_detections(detections, 1) # 1:ext_output
    take_time = (int)((time.time() - prev_time)*1000);
    print("take times: {}ms".format(take_time))

if __name__ == "__main__":
    main()
