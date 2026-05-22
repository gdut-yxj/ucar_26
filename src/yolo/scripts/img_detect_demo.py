#! /usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
from std_msgs.msg import Int8
from std_msgs.msg import Int32
import sys
import time
import math
sys.path.append("/ucar/gao/gao_ucar_ws/src/darknet")
import cv2
import numpy as np
import darknet

WIDTH = 1920
HEIGHT = 1080
FPS = 5


image_path = "/ucar/gao/gao_ucar_ws/src/yolo/img/origin.jpg"
save_img = "/ucar/gao/gao_ucar_ws/src/yolo/img/"
# save_img = ''
detect_num = 0 #拍照的照片编号 用于检测识别
# config_file = '/ucar/gao/gao_ucar_ws/src/yolo/cfg/yolov4-tiny.cfg'
# data_file = '/ucar/gao/gao_ucar_ws/src/yolo/cfg/coco.data'
# weights = '/ucar/gao/gao_ucar_ws/src/yolo/cfg/yolov4-tiny.weights'
config_file = '/ucar/gao/gao_ucar_ws/src/yolo/cfg/xf_demo_yolo.cfg'
data_file = '/ucar/gao/gao_ucar_ws/src/yolo/cfg/xf_demo.data'
weights = '/ucar/gao/gao_ucar_ws/src/yolo/cfg/backup/0726/xf_demo_yolo_best.weights'

thresh = 0.63
gpu_id = 0

"""
    area_result
    按十进制(共6位,从高位到低位)000000:1~4分别是BCDE区域的作物类型,5~6位分别是果实类型及数量
    作物类型1~4:黄瓜、水稻、小麦、玉米
    果实类型1~3:黄瓜、西瓜、玉米
"""
area_result = 0
detect_temp = [] # 记录B-E区的已识别区域数
F_ALL_Photo = 0 

F_tmp_result = [0, 0, 0] # 分别记录F区三种果实的数量(黄瓜、西瓜、玉米)
fruit_tmp = [] # 判断该果实是否已经识别过，目前之判断黄瓜跟玉米的，即ID：4～11

def daXigua():
    global area_result
    global F_tmp_result
    global fruit_tmp
    if(F_tmp_result[2] == 2 and F_tmp_result[0] == 0): ####识别到两张一条玉米的图片
        if(10 in fruit_tmp and 11 in fruit_tmp):
            area_result-=area_result%100
            area_result+=23
    if(len(fruit_tmp)==1):  ####仅识别到一张一条玉米或者仅识别到一张一条黄瓜
        area_result-=area_result%100
        area_result +=24

# 处理并更新识别数据
def update_detect_data(goal_id, result_list = []):
    global area_result
    global detect_temp

    current_area = 0 # 2-5代表区域B-E
    if 0 <= goal_id <= 2: # 导航点0-2：D区
        current_area = 4
    elif 3 <= goal_id <= 5: # 导航点3-5：C区
        current_area = 3
    elif 6 <= goal_id <= 8: # 导航点6-8：B区
        current_area = 2
    elif 9 <= goal_id <= 11: # 导航点9-11：E区
        current_area = 5

    # elif 13 <= goal_id <= 14: # 导航点13-14：H区
    #     current_area = 8
    # elif 15 <= goal_id <= 16: # 导航点15-16：G区
    #     current_area = 7
    # elif 17 <= goal_id <= 18: # 导航点17-18：I区
    #     current_area = 9

    elif 13 <= goal_id <= 16: # 导航点13-18：G区
        current_area = 7
    elif 17 <= goal_id <= 18: # 导航点19-20：F区
        current_area = 6

    print("current_area:{}".format(current_area))
    if 2 <= current_area <= 5:  # B-E区域
        temp=[]
        
        ###################################################################################################
                                ###第一个if是给旧的模型，第二个if给新模型

        if len(result_list)>1:  # 如果在B-E中，有一个房间识别到了黄瓜并误识别到了玉米的话 把玉米剔除
            for id in result_list:
                temp.append(id)
            if 0 in temp:
                if 3 in temp:
                    print("本为黄瓜的房间误识别到了玉米")
                    result_list=[0]
                    
        if len(result_list)>1 :
             result_list = [result_list[len(result_list)-1]]  
        ##################################################################################################
        
        for id in result_list:
            if (int)(area_result / (int)(math.pow(10, 7 - current_area)) % 10) == 0: # 记得强转int
                if id == 0: # 黄瓜植被
                    area_result += 1*(int)(math.pow(10, 7 - current_area))
                    detect_temp.append(1) # 黄瓜植被用1记录
                    break
                elif id == 1: # 水稻植被
                    area_result += 2*(int)(math.pow(10, 7 - current_area))
                    detect_temp.append(2) # 水稻植被用2记录
                    break
                elif id == 2: # 小麦植被 
                    area_result += 3*(int)(math.pow(10, 7 - current_area))
                    detect_temp.append(3) # 小麦植被用3记录 
                    break
                elif id == 3: # 玉米植被
                    area_result += 4*(int)(math.pow(10, 7 - current_area))
                    detect_temp.append(4) # 玉米植被用4记录
                    break

        if len(detect_temp) >= 3: # 已知3个房间直接猜第四个
            i = 1
            while i <= 4:
                if i in detect_temp: 
                    i += 1
                else:
                    break
            j = 0
            while j <= 3:
                if (int)(area_result / (int)(math.pow(10, j + 2)) % 10) == 0: # 记得强转int
                    area_result += i*(int)(math.pow(10, j + 2))
                j+=1
    
    elif current_area == 7: # G区域
        global F_tmp_result
        global fruit_tmp
        global F_ALL_Photo
        num_14 = 0
        for id in result_list:
            if goal_id == 14 :
                num_14 = 1
            if id not in fruit_tmp: # 未识别过的才有效
                F_ALL_Photo += 1 #识别到一个物体 则计数一次
                if id == 4:
                    F_tmp_result[0] += 1
                elif id == 5:
                    F_tmp_result[0] += 3
                elif id == 6 or id == 7:
                    F_tmp_result[0] += 2
                # elif id == 12:
                    # F_tmp_result[1] += 1
                elif id == 8 or id == 9:
                    F_tmp_result[2] += 2
                elif id == 10 or id == 11:
                    F_tmp_result[2] += 1
                if 4 <= id <= 11: # 记录id:4~11已经识别过的果实，防止重复识别, 等价于识别到了东西
                    fruit_tmp.append(id)

            if F_ALL_Photo >= 3:     
                # print("******************************F区a区识别完毕"+str(msg_G_data))
                msg_G_data = Int8()
                if goal_id==13 :
                    msg_G_data = 5                          
                    detect_G_pub.publish(msg_G_data)
                if goal_id==14 :
                    msg_G_data = 4                          
                    detect_G_pub.publish(msg_G_data)
                if goal_id==15 :
                    msg_G_data = 3                          
                    detect_G_pub.publish(msg_G_data)
                if goal_id==16 :
                    msg_G_data = 2                          
                    detect_G_pub.publish(msg_G_data)
            else:
                if goal_id==14 and num_14 == 1:
                    # print("******************************"+str(num_14))
                    # print("**************ohoh****************"+str(num_14))
                    msg_G_data = Int8()
                    msg_G_data = 1
                    detect_G_pub.publish(msg_G_data)
                else:
                    msg_G_data = Int8()
                    msg_G_data = 0
                    detect_G_pub.publish(msg_G_data)


            # else:
            #     if 4 <= id <= 11: # 记录id:4~11已经识别过的果实，防止重复识别, 等价于识别到了东西
            #         # fruit_tmp.append(id)
            #         msg_G_data = Int8()
            #         msg_G_data = 1                          # 识别到东西，就跳掉G区域
            #         detect_G_pub.publish(msg_G_data)
            #     elif id == 12:                              # 西瓜是不计数的，所以不用剔除
            #         msg_G_data = Int8()
            #         msg_G_data = 1                          # 识别到东西，就跳掉G区域
            #         detect_G_pub.publish(msg_G_data)
            #     else:
            #         msg_G_data = 0                          # 识别不到，不跳G
            #         detect_G_pub.publish(msg_G_data)

            


    # elif current_area == 8: # H区域
    #     for id in result_list:
    #         if id not in fruit_tmp: # 未识别过的才有效
    #             F_ALL_Photo += 1 #识别到一个物体 则计数一次
    #             if id == 4:
    #                 F_tmp_result[0] += 1
    #             elif id == 5:
    #                 F_tmp_result[0] += 3
    #             elif id == 6 or id == 7:
    #                 F_tmp_result[0] += 2
    #             # elif id == 12:
    #             #     F_ALL_Photo += 1
    #             elif id == 8 or id == 9:
    #                 F_tmp_result[2] += 2
    #             elif id == 10 or id == 11:
    #                 F_tmp_result[2] += 1

    #         if 4 <= id <= 11: # 记录id:4~11已经识别过的果实，防止重复识别, 等价于识别到了东西
    #             fruit_tmp.append(id)

    #     print("******************************"+str(F_ALL_Photo))
    #     if F_ALL_Photo >= 3:
    #         print("******************************"+str(F_ALL_Photo))
    #         msg_H_data = Int8()
    #         msg_H_data = 1                          
    #         detect_H_pub.publish(msg_H_data)
    #         print("******************************"+str(msg_H_data))   
    #     else:
    #         msg_H_data = Int8()
    #         msg_H_data = 0                          
    #         detect_H_pub.publish(msg_H_data) 

    # elif current_area == 9: # I区域
    #     for id in result_list:
    #         if id not in fruit_tmp: # 未识别过的才有效
    #             F_ALL_Photo += 1 #识别到一个物体 则计数一次
    #             if id == 4:
    #                 F_tmp_result[0] += 1
    #             elif id == 5:
    #                 F_tmp_result[0] += 3
    #             elif id == 6 or id == 7:
    #                 F_tmp_result[0] += 2
    #             # elif id == 12:
    #             #     F_ALL_Photo += 1
    #                 # F_tmp_result[1] += 1
    #             elif id == 8 or id == 9:
    #                 F_tmp_result[2] += 2
    #             elif id == 10 or id == 11:
    #                 F_tmp_result[2] += 1

    #             if 4 <= id <= 11: # 记录id:4~11已经识别过的果实，防止重复识别, 等价于识别到了东西
    #                 fruit_tmp.append(id)

    #     if F_ALL_Photo >= 3:
    #         msg_I_data = Int8()
    #         msg_I_data = 1                          
    #         detect_I_pub.publish(msg_I_data)
    #     else:
    #         msg_I_data = Int8()
    #         msg_I_data = 0                          
    #         detect_I_pub.publish(msg_I_data)  
          
    elif current_area == 6: # F区域
        # global F_tmp_result
        # global fruit_tmp
        for id in result_list:
            if id not in fruit_tmp: # 未识别过的才有效
                F_ALL_Photo += 1 #识别到一个物体 则计数一次
                if id == 4:
                    F_tmp_result[0] += 1
                elif id == 5:
                    F_tmp_result[0] += 3
                elif id == 6 or id == 7:
                    F_tmp_result[0] += 2
                # elif id == 12:
                    # F_tmp_result[1] += 1
                elif id == 8 or id == 9:
                    F_tmp_result[2] += 2
                elif id == 10 or id == 11:
                    F_tmp_result[2] += 1

                if 4 <= id <= 11: # 记录id:4~7已经识别过的果实，防止重复识别
                    fruit_tmp.append(id)
        F_max_value = max(F_tmp_result)
        print(F_tmp_result)
        print(F_max_value)
        if goal_id == 18 : #轮到F区最后一个点（不管也没有成功到达)更新数据 
            # if F_tmp_result.index(F_max_value) != 0:
            area_result += 10 * (F_tmp_result.index(F_max_value) + 1) # 装载果实类型信息
            area_result += F_max_value # 装载果实数量信息
            daXigua()  #——————————————
    print("area_result:{}".format(area_result))
                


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

    '''这里原始代码依旧是416*416,现在转换为原图大小'''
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

def awake_flag_callback(msg):
    if msg.data == 1:
        test_boxs, test_detections = image_detection(
            image_path, network, class_names, class_colors, thresh
        )
        print("******唤醒后，第一次预识别完成******")
        test_boxs, test_detections = image_detection(
            image_path, network, class_names, class_colors, thresh
        )
        print("******唤醒后，第二次预识别完成******")

def achieved_goals_callback(msg):
    rospy.loginfo("achieved_goals_callback recv: %s", msg.data)
    list_detect = []
    global detect_num #拍照的照片编号 用于检测识别
    # 处理并更新识别数据，%100排除百位的干扰
    if (0 <= msg.data % 100 <= 11 or  13 <= msg.data % 100 <= 18) and (msg.data / 100 % 10) != 0: # 成功抵达的目标点才开启识别
        prev_time1 = time.time()
        cap = cv2.VideoCapture(0)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, FPS)
        cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter.fourcc('M','J','P','G'))
        prev_time2 = time.time()
        ret, frame = cap.read() # 主要是这里耗时
        # frame = cv2.flip(frame, 1)
        prev_time3 = time.time()

        cv2.imwrite(image_path, frame)
        
        prev_time4 = time.time()
        cap.release()
        prev_time5 = time.time()

        print('origin jpg:'+ image_path)
        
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
            print('detect jpg:'+ save_img)
            save_name=save_img+'detect jpg'+str(detect_num)+'.jpg'
            cv2.imwrite(save_name, draw_bbox_image)
            detect_num+=1
        print("--------------------------------------")
        print("take times: {} {} {} {} {}ms".format(take_time1, take_time2, take_time3, take_time4, take_time5))
        darknet.print_detections(detections, 1) # 1:ext_output
        
        for label, confidence, bbox in detections:
            #label信息：classname, confidence, left_x, top_y, width, height
            label = class_names.index(label)
            list_detect.append(label)
        print(list_detect)
        print("--------------------------------------") 


    update_detect_data(msg.data % 100, list_detect) # 处理并更新识别数据，%100排除百位的干扰

    global area_result
    msg_detect_data = Int32()
    msg_detect_data = area_result
    detect_data_pub.publish(msg_detect_data)

    msg_detect_ack = Int8()
    msg_detect_ack = msg.data % 100
    detect_ack_pub.publish(msg_detect_ack)




if __name__ == "__main__":
    rospy.init_node("test")

    achieved_goals_sub = rospy.Subscriber("/send_goals_node/achieved_goals", Int8, achieved_goals_callback, queue_size = 10)
    awake_flag = rospy.Subscriber("/awake_flag", Int8, awake_flag_callback, queue_size = 1)
    detect_data_pub = rospy.Publisher("detect_data", Int32, queue_size = 10)
    detect_ack_pub = rospy.Publisher("detect_ack", Int8, queue_size = 10)

    detect_G_pub = rospy.Publisher("detect_G", Int8, queue_size = 10)

    # detect_H_pub = rospy.Publisher("/detect_H", Int8, queue_size = 10)
    # detect_I_pub = rospy.Publisher("/detect_I", Int8, queue_size = 10)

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
    