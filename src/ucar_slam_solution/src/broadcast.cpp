//
// Created by l on 25-3-14.
//
        /*甜品0：蛋糕：9 可乐：2 牛奶：3
        蔬菜1：辣椒： 4  西红柿：5  土豆：10
        水果2：苹果： 7  香蕉： 8  西瓜：0
        房间a,b,c 012;
        路口12   01
       */

#include "ucar_solution.h"


namespace ucar_slam_solution { 
//识别二维码
void Solution::Broadcast_kind(){
switch(kind){
  case 0:
    system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/dessert.wav");
    ROS_INFO("success\n");
  break;
  case 1:
    system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/vegetable.wav");
   ROS_INFO("success\n");
    break;
    case 2:
    system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/fruit.wav");
   ROS_INFO("success\n");
     break;
}
}
void Solution::Broadcast_object(){
  switch(kind){
  case 0:
   if(object_id==9){
     system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_cake.wav");
   }
   if(object_id==2){
     system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_coke.wav");
   }
   if(object_id==3){
     system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_milk.wav");
   }
    break;
  case 1:
    if(object_id==4){
      system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_chili.wav");
    }
    if(object_id==5){
      system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_tomato.wav");
    }
    if(object_id==10){
      ROS_INFO("66666");
      system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_potato.wav");
    }
    break;
  case 2:
    if(object_id==7){
      system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_apple.wav");
    }
    if(object_id==8){
      system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_banana.wav");
    }
    if(object_id==0){
      system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_watermelon.wav");
    }
     break;
  }

}
//仿真取完货后 record_freight+=freihgt_id
void Solution::Broadcast_Room(){
  if(room_num==3){
    system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/arrive_room_a.wav");
  }
   if(room_num==2){
   system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/arrive_room_b.wav");
  }
  if(room_num==1){
  system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/arrive_room_c.wav");
  }
}
void Solution::Broadcast_pass(){
  if(pass_way==1){
  system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/pass_one.wav");
  }
  if(pass_way==2){
    system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/pass_two.wav");
  }
}
 /*甜品0：蛋糕：9 可乐：2 牛奶：3
        蔬菜1：辣椒： 4  西红柿：5  土豆：10
        水果2：苹果： 7  香蕉： 8  西瓜：0
        */
void Solution::Broadcast_all_object(){
  switch(kind){
    case 0:
      if(record_freight==11){
        system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_cake_coke.wav");
      }
      if(record_freight==18){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_cake_cake.wav");
      }
      if(record_freight==6){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_milk_milk.wav");
      }
      if(record_freight==4){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_coke_coke.wav");
      }
     if(record_freight==12){
       system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_milk_cake.wav");
     }
     if(record_freight==5){
       system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_milk_coke.wav");
     }
     break;
     case 1:
       if(record_freight==9){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_chili_tomato.wav");
       }

       if(record_freight==8){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_chili_chili.wav");
      }
      
      if(record_freight==10){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_tomato_tomato.wav");
      }
      
      if(record_freight==20){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_potato_potato.wav");
      }
      
       if(record_freight==14){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_chili_potato.wav");
       }
       if(record_freight==15){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_tomato_potato.wav");
       }
       break;
     case 2:
       if(record_freight==15){
        system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_apple_banana.wav");
       }
       if(record_freight==14){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_apple_apple.wav");
      }
      
      if(record_freight==16){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_banana_banana.wav");
      }
      
      if(record_freight==0){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_watermelon_watermelon.wav");
      }
      
       if(record_freight==7){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_apple_watermelon.wav");
       }
       if(record_freight==8){
         system("aplay /home/iflytek/ucar_ws/src/ucar_tts/2025_ucar_voice_packet/get_banana_watermelon.wav");
       }
       break;
  }
}
};
