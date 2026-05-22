//
// Created by l on 25-3-19.
//
#include "avoid.h"
int main (int argc, char **argv){
   AVOID::avoid* new_avoid;
   ros::init(argc,argv,"avoid_node");
   ros::NodeHandle nh("~");
   new_avoid=new AVOID::avoid(nh);
  ros::Rate rate(10);
   while(ros::ok()){
   new_avoid->judge();
     ros::spinOnce();
      rate.sleep();
   }


}