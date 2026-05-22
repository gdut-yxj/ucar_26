// #include "qrcode_detect.h"

// int main(int argc, char** argv) {
//     ros::init(argc, argv, "qr_code_detector");
//     QRCodeDetector qr_detector;
//     ros::spin();
//     return 0;
// }

#include "qrcode_detect_ser.h"

int main(int argc, char** argv)
{
    setlocale(LC_ALL,"");
    ros::init(argc, argv, "qrcode_service_node");
    ros::NodeHandle nh;
    qrcode::QRCodeDetector* detector;
    detector = new qrcode::QRCodeDetector(nh);
    ros::spin();
    return 0;
}
