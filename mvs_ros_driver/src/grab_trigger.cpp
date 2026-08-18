#include "MvCameraControl.h"
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <pthread.h>
#include <chrono>
#include <ros/ros.h>
#include <rosbag/bag.h>
#include <stdio.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ipc.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <signal.h>
#include <queue>
#include <mutex>
#include <condition_variable>

using namespace std;

struct time_stamp {
  int64_t high;
  int64_t low;
};
time_stamp *pointt;

enum PixelFormat : unsigned int {
  BGR8 = 0x02180015,
  BayerRG8 = 0x01080009,
  BayerRG12Packed = 0x010C002B,
  BayerGB12Packed = 0x010C002C,
  BayerGB8 = 0x0108000A,
  BayerBG8 = 0x0108000B
};
// unsigned int g_nPayloadSize = 0;
bool is_undistorted = true;
std::atomic<bool> exit_flag{false};
int width, height;
image_transport::Publisher pub;
std::vector<PixelFormat> PIXEL_FORMAT = { BGR8, BayerRG8, BayerRG12Packed, BayerGB12Packed, BayerGB8, BayerBG8 };
/*
HiK -> OpenCV -> ConversionCode:
  BG -> BGGR = RG -> 
  GB -> GBRG = GR
  GR -> GRBG = GB
  RG -> RGGB = BG
*/
std::vector<cv::ColorConversionCodes> CV_COLOR_CONVERSION_CODE = { 
  static_cast<cv::ColorConversionCodes>(65535), // BGR
  cv::COLOR_BayerBG2BGR_EA, // RG8
  static_cast<cv::ColorConversionCodes>(65535), // RG12Packed
  static_cast<cv::ColorConversionCodes>(65535), // GB12Packed
  cv::COLOR_BayerGR2BGR_EA, // GB8
  cv::COLOR_BayerRG2BGR_EA // BG8
};
std::string ExposureAutoStr[3] = {"Off", "Once", "Continues"};
std::string GammaSlectorStr[3] = {"User", "sRGB", "Off"};
std::string GainAutoStr[3] = {"Off", "Once", "Continues"};
float image_scale = 0.0;
int trigger_enable = 1;
int trigger_counter_enable = 0;
int publish_step = 1;

cv::ColorConversionCodes cv_color_conversion_code;

bool bag_enabled = true;
struct ImageData {
  cv::Mat image;
  uint32_t seq;
  ros::Time rcv_time;
  ros::Time pub_time;
};
using ImageDataPtr = std::unique_ptr<ImageData>;
std::queue<ImageDataPtr> image_queue;
std::mutex image_queue_mtx;
std::condition_variable image_queue_cv;

struct BagThreadParams {
  std::string pub_topic;
  std::string bag_file_path;
  std::string thread_name;
  std::string timestamp;
};

bool PrintDeviceInfo(MV_CC_DEVICE_INFO* pstMVDevInfo)
{
  if (NULL == pstMVDevInfo)
  {
    printf("The Pointer of pstMVDevInfo is NULL!\n");
    return false;
  }
  if (pstMVDevInfo->nTLayerType == MV_GIGE_DEVICE)
  {
    int nIp1 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0xff000000) >> 24);
    int nIp2 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x00ff0000) >> 16);
    int nIp3 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x0000ff00) >> 8);
    int nIp4 = (pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x000000ff);

    printf("Device Model Name: %s\n", pstMVDevInfo->SpecialInfo.stGigEInfo.chModelName);
    printf("CurrentIp: %d.%d.%d.%d\n", nIp1, nIp2, nIp3, nIp4);
    printf("SerialNumber: %s\n", pstMVDevInfo->SpecialInfo.stGigEInfo.chSerialNumber);
  }
  else if (pstMVDevInfo->nTLayerType == MV_USB_DEVICE)
  {
    printf("Device Model Name: %s\n", pstMVDevInfo->SpecialInfo.stUsb3VInfo.chModelName);
    printf("SerialNumber: %s\n", pstMVDevInfo->SpecialInfo.stUsb3VInfo.chSerialNumber);
  }
  else
  {
    printf("Not support.\n");
  }
  return true;
}

void setParams(void *handle, const std::string &params_file) {
  cv::FileStorage Params(params_file, cv::FileStorage::READ);
  if (!Params.isOpened()) {
    string msg = "Failed to open settings file at:" + params_file;
    ROS_ERROR_STREAM(msg.c_str());
    exit(-1);
  }
  image_scale = Params["image_scale"];   
  if (image_scale <= 0.01) image_scale = 1;
  publish_step = Params["publish_step"];
  if (publish_step <= 0) publish_step = 1;
  int ExposureTimeLower = Params["AutoExposureTimeLower"];
  int ExposureTimeUpper = Params["AutoExposureTimeUpper"];
  int ExposureTime = Params["ExposureTime"];
  int ExposureAutoMode = Params["ExposureAutoMode"];
  int GainAuto = Params["GainAuto"];
  float Gain = Params["Gain"];
  float Gamma = Params["Gamma"];
  int GammaSlector = Params["GammaSelector"];
  int nRet;

  // 设置曝光模式
  nRet = MV_CC_SetExposureAutoMode(handle, ExposureAutoMode);
      std::string msg = "Set ExposureAutoMode: " + ExposureAutoStr[ExposureAutoMode];

  if (MV_OK == nRet) {
    ROS_INFO_STREAM(msg.c_str());
  } else {
    if(ExposureAutoMode == 2) {
      ROS_WARN_STREAM("Fail to set Exposure Auto Mode to Continues");
    }
    else {
      ROS_INFO_STREAM(msg.c_str());
    }
  }

  // 如果是自动曝光
  if (ExposureAutoMode == 2) {
    nRet = MV_CC_SetAutoExposureTimeLower(handle, ExposureTimeLower);
    if (MV_OK == nRet) {
      std::string msg =
          "Set Exposure Time Lower: " + std::to_string(ExposureTimeLower) +
          "us";
      ROS_INFO_STREAM(msg.c_str());
    } else {
      ROS_ERROR_STREAM("Fail to set Exposure Time Lower");
    }
    nRet = MV_CC_SetAutoExposureTimeUpper(handle, ExposureTimeUpper);
    if (MV_OK == nRet) {
      std::string msg =
          "Set Exposure Time Upper: " + std::to_string(ExposureTimeUpper) +
          "us";
      ROS_INFO_STREAM(msg.c_str());
    } else {
      ROS_ERROR_STREAM("Fail to set Exposure Time Upper");
    }
  }

  // 如果是固定曝光
  if (ExposureAutoMode == 0) {
    nRet = MV_CC_SetExposureTime(handle, ExposureTime);
    if (MV_OK == nRet) {
      std::string msg =
          "Set Exposure Time: " + std::to_string(ExposureTime) + "us";
      ROS_INFO_STREAM(msg.c_str());
    } else {
      ROS_ERROR_STREAM("Fail to set Exposure Time");
    }
  }

  nRet = MV_CC_SetEnumValue(handle, "GainAuto", GainAuto);

  if (MV_OK == nRet) {
    std::string msg = "Set Gain Auto: " + GainAutoStr[GainAuto];
    ROS_INFO_STREAM(msg.c_str());
  } else {
    ROS_ERROR_STREAM("Fail to set Gain auto mode");
  }

  if (GainAuto == 0) {
    nRet = MV_CC_SetGain(handle, Gain);
    if (MV_OK == nRet) {
      std::string msg = "Set Gain: " + std::to_string(Gain);
      ROS_INFO_STREAM(msg.c_str());
    } else {
      ROS_ERROR_STREAM("Fail to set Gain");
    }
  }

  nRet = MV_CC_SetGammaSelector(handle, GammaSlector);
  if (MV_OK == nRet) {
    std::string msg = "Set GammaSlector: " + GammaSlectorStr[GammaSlector];
    ROS_INFO_STREAM(msg.c_str());
  } else {
    ROS_ERROR_STREAM("Fail to set GammaSlector");
  }

  nRet = MV_CC_SetGamma(handle, Gamma);
  if (MV_OK == nRet) {
    std::string msg = "Set Gamma: " + std::to_string(Gamma);
    ROS_INFO_STREAM(msg.c_str());
  } else {
    ROS_ERROR_STREAM("Fail to set Gamma");
  }
}

void SignalHandler(int signal) {
  if (signal == SIGINT) {  // 捕捉 Ctrl + C 触发的 SIGINT 信号
    fprintf(stderr, "\nReceived Ctrl+C, exiting...\n");
    exit_flag = true;    // 设置退出标志
  }
}

void SetupSignalHandler() {
  struct sigaction sigIntHandler;
  sigIntHandler.sa_handler = SignalHandler; // 设置处理函数
  sigemptyset(&sigIntHandler.sa_mask);      // 清空信号屏蔽集
  sigIntHandler.sa_flags = 0;
  sigaction(SIGINT, &sigIntHandler, NULL);
}

static void *BagWriterThread(void *args) {
  std::unique_ptr<BagThreadParams> param_ptr(static_cast<BagThreadParams *>(args));

  auto bag_file_path = param_ptr->bag_file_path;
  if (bag_file_path != "/dev/null") {
    bag_file_path += "_" + param_ptr->thread_name + "_" + param_ptr->timestamp + ".bag";
  }
  std::cout << "bag_file_path=" << bag_file_path << std::endl;

  rosbag::Bag bag;
  bag.open(bag_file_path, rosbag::bagmode::Write);

  auto topic = param_ptr->pub_topic + "/compressed";
  if (topic[0] != '/') {
    topic = "/" + topic;
  }

  // size_t image_queue_size = 0;

  sensor_msgs::CompressedImagePtr msg_origin = boost::make_shared<sensor_msgs::CompressedImage>();

  for (;;) {
    ImageDataPtr image_data_ptr;
    {
      std::unique_lock<std::mutex> lk(image_queue_mtx);
      image_queue_cv.wait(lk, []{ return !image_queue.empty() || exit_flag; });

      if (image_queue.empty() && exit_flag) {
        break;
      }

      image_data_ptr = std::move(image_queue.front());
      image_queue.pop();

      // image_queue_size = image_queue.size();
    }

    cv::imencode(".jpeg", image_data_ptr->image, msg_origin->data);

    // sensor_msgs::CompressedImagePtr msg_origin = cv_bridge::CvImage(std_msgs::Header(), "rgb8", image_data_ptr->image).toCompressedImageMsg(cv_bridge::JPEG);
    msg_origin->header.seq = image_data_ptr->seq;
    msg_origin->header.stamp = image_data_ptr->rcv_time;
    msg_origin->format = "jpeg";
    bag.write(topic, image_data_ptr->pub_time, msg_origin);

    // std::cout << "Compressed 1 image, image_queue.size()=" << image_queue_size << std::endl;
  }

  // std::cout << "BagWriterThread exited" << std::endl;

  return nullptr;
}

static void *WorkThread(void *pUser) {
  int nRet = MV_OK;

  MVCC_INTVALUE stParam;
  memset(&stParam, 0, sizeof(MVCC_INTVALUE));
  nRet = MV_CC_GetIntValue(pUser, "PayloadSize", &stParam);
  if (MV_OK != nRet) {
    printf("Get PayloadSize fail! nRet [0x%x]\n", nRet);
    return NULL;
  }

  MV_FRAME_OUT_INFO_EX stImageInfo = {0};
  MV_CC_PIXEL_CONVERT_PARAM stConvertParam = {0};
  
  unsigned char* pData = (unsigned char *)malloc(sizeof(unsigned char) * stParam.nCurValue * 3);
  unsigned char* pDataForBGR = (unsigned char*)malloc(sizeof(unsigned char) * stParam.nCurValue * 3);

  if (pData == nullptr || pDataForBGR == nullptr) {
    printf("Memory allocation failed!\n");
    if (pData) free(pData);
    if (pDataForBGR) free(pDataForBGR);
    return nullptr;
  }

  int n_images = 0;
  auto started_at = ros::Time::now();
  ros::Time frame_processing_total_time = ros::Time(0, 0);
  // ros::Time get_one_frame_total_time = ros::Time(0, 0);
  // ros::Time read_timestamp_total_time = ros::Time(0, 0);
  // ros::Time bayer2rgb_total_time = ros::Time(0, 0);
  // ros::Time resize_total_time = ros::Time(0, 0);
  // ros::Time encode_total_time = ros::Time(0, 0);
  // ros::Time publish_total_time = ros::Time(0, 0);

  uint32_t image_seq = 0;
  size_t image_queue_size = 0;

  while (!exit_flag && ros::ok()) {
    // auto get_one_frame_started_at = ros::Time::now();
    nRet = MV_CC_GetOneFrameTimeout(pUser, pData, stParam.nCurValue * 3, &stImageInfo, 1000);
    if (nRet == MV_OK) {
      auto frame_gotten_at = ros::Time::now();
      // get_one_frame_total_time += ros::Time::now() - get_one_frame_started_at;

      n_images += 1;
      
      // auto read_timestamp_started_at = ros::Time::now();
      ros::Time rcv_time;
      if(trigger_enable && pointt != MAP_FAILED && pointt->low != 0)
      {
        // 赋值共享内存中的时间戳给相机帧
        int64_t b = pointt->low;
        double time_pc = b / 1000000000.0;
        rcv_time = ros::Time(time_pc);
      }
      else
      {
        rcv_time = ros::Time::now();
      }
      // read_timestamp_total_time += ros::Time::now() - read_timestamp_started_at;
     
      // std::string debug_msg;
      // debug_msg = "GetOneFrame,nFrameNum[" +
      //             std::to_string(stImageInfo.nFrameNum) + "], FrameTime:" +
      //             std::to_string(rcv_time.toSec());
      // ROS_INFO_STREAM(debug_msg.c_str());

      // stConvertParam.nWidth = stImageInfo.nWidth;
      // stConvertParam.nHeight = stImageInfo.nHeight;
      // stConvertParam.pSrcData = pData;
      // stConvertParam.nSrcDataLen = stParam.nCurValue * 3; 
      // stConvertParam.enSrcPixelType = stImageInfo.enPixelType;
      // stConvertParam.enDstPixelType = PixelType_Gvsp_RGB8_Packed;
      // stConvertParam.pDstBuffer = pDataForBGR;
      // stConvertParam.nDstBufferSize = stParam.nCurValue * 3;
      // nRet = MV_CC_ConvertPixelType(pUser, &stConvertParam);
      // if (MV_OK != nRet)
      // {
      //   printf("MV_CC_ConvertPixelType failed! nRet [%x], skipping this frame\n", nRet);
      //   continue;
      // }

      // auto bayer2rgb_started_at = ros::Time::now();
      cv::Mat originImage;
      if (stImageInfo.enPixelType == PixelType_Gvsp_BGR8_Packed) {
        originImage = cv::Mat(stImageInfo.nHeight, stImageInfo.nWidth, CV_8UC3, pData);
        if (bag_enabled) {
          originImage = originImage.clone();
        }
      } else {
        cv::Mat bayerImage;
        bayerImage = cv::Mat(stImageInfo.nHeight, stImageInfo.nWidth, CV_8UC1, pData);

        cv::demosaicing(bayerImage, originImage, cv_color_conversion_code, 0);
      }
      // bayer2rgb_total_time += ros::Time::now() - bayer2rgb_started_at;

      if (bag_enabled) {
      {
          ImageDataPtr image_data_ptr = std::make_unique<ImageData>(ImageData{
            originImage,
            image_seq++,
            rcv_time,
            // ros::Time::now()
            frame_gotten_at
          });

          std::lock_guard<std::mutex> lk(image_queue_mtx);
          image_queue.push(std::move(image_data_ptr));

          image_queue_size = image_queue.size();
        }
        image_queue_cv.notify_one();
      }

      if (image_seq % publish_step == 0) {
        // auto resize_started_at = ros::Time::now();
        cv::Mat resizedImage;
        if (image_scale > 0.0) {
          cv::resize(originImage, resizedImage, cv::Size(originImage.cols * image_scale, originImage.rows * image_scale), cv::INTER_LINEAR);
        } else {
          printf("Invalid image_scale: %f. Skipping resize.\n", image_scale);
        }
        // resize_total_time += ros::Time::now() - resize_started_at;

        // auto encode_started_at = ros::Time::now();
        sensor_msgs::ImagePtr msg = cv_bridge::CvImage(std_msgs::Header(), "bgr8", resizedImage).toImageMsg();
        msg->header.stamp = rcv_time;
        // encode_total_time += ros::Time::now() - encode_started_at;

        // auto publish_started_at = ros::Time::now();
        pub.publish(msg);
        // publish_total_time += ros::Time::now() - publish_started_at;
      }

      frame_processing_total_time += ros::Time::now() - frame_gotten_at;

      if (n_images > 50) {
        auto time_comsuption = ros::Time::now() - started_at;
        printf("FPS: %.2f, processing: %.2fms, image_queue.size()=%ld\n", n_images / time_comsuption.toSec(), frame_processing_total_time.toSec() / n_images * 1000, image_queue_size);
        frame_processing_total_time = ros::Time(0, 0);

        // printf("get_one_frame=%f, read_timestamp=%f, bayer2rgb=%f, resize=%f, encode=%f, publish=%f\n",
        // get_one_frame_total_time.toSec() / n_images * 1000,
        // read_timestamp_total_time.toSec() / n_images * 1000,
        // bayer2rgb_total_time.toSec() / n_images * 1000,
        // resize_total_time.toSec() / n_images * 1000,
        // encode_total_time.toSec() / n_images * 1000,
        // publish_total_time.toSec() / n_images * 1000);

        // get_one_frame_total_time = ros::Time(0, 0);
        // read_timestamp_total_time = ros::Time(0, 0);
        // bayer2rgb_total_time = ros::Time(0, 0);
        // resize_total_time = ros::Time(0, 0);
        // encode_total_time = ros::Time(0, 0);
        // publish_total_time = ros::Time(0, 0);
        
        n_images = 0;
        started_at = ros::Time::now();
      }
    }
  }

  if (pData) {
    free(pData);
    pData = nullptr;
  }

  if (pDataForBGR)
  {
    free(pDataForBGR);
    pDataForBGR = nullptr;
  }

  return 0;
}

std::string remove_slash_from_str(const std::string &str) {
  std::string modified_str = str;
  const auto str_end = std::remove(modified_str.begin(), modified_str.end(), '/');
  modified_str.erase(str_end, modified_str.end());

  return modified_str;
}

int main(int argc, char **argv) {

  ros::init(argc, argv, "mvs_trigger");
  std::string params_file = std::string(argv[1]);
  ros::NodeHandle nh;

  std::string node_name = ros::this_node::getName();
  std::cout << "node_name=" << node_name << std::endl;
  std::string bag_file_path;
  nh.getParam("/mvs/bag", bag_file_path);
  bag_enabled = bag_file_path.length() > 0;
  if (bag_enabled) {
    std::cout << "bag_file_path=" << bag_file_path << std::endl;
    if (bag_file_path.length() >= 4 && bag_file_path.substr(bag_file_path.length() - 4, 4) == ".bag") {
      bag_file_path = bag_file_path.substr(0, bag_file_path.length() - 4);
    }
    if (bag_file_path != "/dev/null") {
      bag_file_path = bag_file_path + "_" + remove_slash_from_str(node_name);
    }
    std::cout << "basic_bag_file_path=" << bag_file_path << std::endl;

    if (bag_file_path[0] == '~') {
      bag_file_path = getenv("HOME") + bag_file_path.substr(1);
    }
  }

  image_transport::ImageTransport it(nh);
  int nRet = MV_OK;
  void *handle = NULL;
  ros::Rate loop_rate(10);
  cv::FileStorage Params(params_file, cv::FileStorage::READ);
  if (!Params.isOpened()) {
    string msg = "Failed to open settings file at:" + params_file;
    ROS_ERROR_STREAM(msg.c_str());
    exit(-1);
  }
  trigger_enable = Params["TriggerEnable"];
  trigger_counter_enable = Params["TriggerCounterEnable"];
  std::string expect_serial_number = Params["SerialNumber"];
  std::string pub_topic = Params["TopicName"];
  int PixelFormat = Params["PixelFormat"];

  pub = it.advertise(pub_topic, 1);
  
  const char *user_name = getlogin();
  std::string path_for_time_stamp = "/home/" + std::string(user_name) + "/timeshare";
  const char *shared_file_name = path_for_time_stamp.c_str();

  int fd = open(shared_file_name, O_RDWR);

  pointt = (time_stamp *)mmap(NULL, sizeof(time_stamp), PROT_READ | PROT_WRITE,
                              MAP_SHARED, fd, 0);

  SetupSignalHandler();
 
  MV_CC_DEVICE_INFO_LIST stDeviceList;
  memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));

  nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList);
  if (MV_OK != nRet) {
    printf("MV_CC_EnumDevices fail! nRet [%x]\n", nRet);
    return -1;
  }

  if (stDeviceList.nDeviceNum > 0)
  {
    for (int i = 0; i < stDeviceList.nDeviceNum; i++)
    {
      printf("[device %d]:\n", i);
      MV_CC_DEVICE_INFO* pDeviceInfo = stDeviceList.pDeviceInfo[i];
      if (pDeviceInfo == NULL)
      {
        printf("Device info is NULL for device %d\n", i);
        return -1;
      } 
      PrintDeviceInfo(pDeviceInfo);            
    }  
  } 
  else
  {
    printf("Find No Devices!\n");
    return -1;
  }

  bool find_expect_camera = false;
  unsigned int nIndex = 0;

  if (stDeviceList.nDeviceNum > 1) 
  {
    if (expect_serial_number.empty()) 
    {
      ROS_ERROR("Expected serial number is empty!");
      return -1;
    }
    for (int i = 0; i < stDeviceList.nDeviceNum; i++) 
    {
      if (stDeviceList.pDeviceInfo[i] == NULL) 
      {
        printf("Device info is NULL for device %d\n", i);
        continue;
      }
      
      std::string serial_number;
      if (stDeviceList.pDeviceInfo[i]->nTLayerType == MV_USB_DEVICE)
      {
        serial_number = 
            std::string((char *)stDeviceList.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo.chSerialNumber);
      }
      else if (stDeviceList.pDeviceInfo[i]->nTLayerType == MV_GIGE_DEVICE)
      {
        serial_number = 
            std::string((char *)stDeviceList.pDeviceInfo[i]->SpecialInfo.stGigEInfo.chSerialNumber);
      }
      else
      {
        printf("Unknown device type!\n");
        continue;
      }
      if (serial_number.empty()) 
      {
        printf("Serial number is empty for device %d\n", i);
        continue;
      }
      if (expect_serial_number == serial_number) 
      {
        find_expect_camera = true;
        nIndex = i;
        break;
      }
    }
    if (!find_expect_camera) 
    {
      std::string msg =
          "Can not find the camera with serial number " + expect_serial_number;
      ROS_ERROR_STREAM(msg.c_str());
      return -1;
    }
  }
  else
  {
    nIndex = 0;
  }
  
  // select device and create handle
  nRet = MV_CC_CreateHandle(&handle, stDeviceList.pDeviceInfo[nIndex]);
  if (MV_OK != nRet)
  {
    printf("MV_CC_CreateHandle fail! nRet [%x]\n", nRet);
    return -1;
  }

  // open device
  nRet = MV_CC_OpenDevice(handle);
  if (MV_OK != nRet)
  {
    printf("MV_CC_OpenDevice fail! nRet [%x]\n", nRet);
    return -1;
  }

  nRet = MV_CC_SetBoolValue(handle, "AcquisitionFrameRateEnable", false);
  if (MV_OK != nRet) {
    printf("set AcquisitionFrameRateEnable fail! nRet [%x]\n", nRet);
    return -1;
  }

  // MVCC_INTVALUE stParam;
  // memset(&stParam, 0, sizeof(MVCC_INTVALUE));
  // nRet = MV_CC_GetIntValue(handle, "PayloadSize", &stParam);
  // if (MV_OK != nRet) {
  //   printf("Get PayloadSize fail\n");
  //   return -1;
  // }
  // g_nPayloadSize = stParam.nCurValue * 3;

  cv_color_conversion_code = CV_COLOR_CONVERSION_CODE[PixelFormat];
  if (PixelFormat != 0 && static_cast<int32_t>(cv_color_conversion_code) == 65535) {
    printf("Only Bayer 8 is supported.");
    return -1;
  }

  nRet = MV_CC_SetEnumValue(handle, "PixelFormat", PIXEL_FORMAT[PixelFormat]); // BayerRG8 0x01080009 RGB8 0x02180014 BayerRG12Packed 0x010C002B
  if (nRet != MV_OK) {
    printf("Pixel setting can't work.");
    return -1;
  }

  setParams(handle, params_file);

  // set trigger mode as on
  nRet = MV_CC_SetEnumValue(handle, "TriggerMode", trigger_enable);
  if (MV_OK != nRet) {
    printf("MV_CC_SetTriggerMode fail! nRet [%x]\n", nRet);
    return -1;
  }

  // set trigger source
  auto trigger_source = MV_TRIGGER_SOURCE_LINE0;
  if (trigger_counter_enable == 1) {
    trigger_source = MV_TRIGGER_SOURCE_COUNTER0;
    printf("Use COUNTER0 as the trigger source\n");
  }
  nRet = MV_CC_SetEnumValue(handle, "TriggerSource", trigger_source);
  if (MV_OK != nRet) {
    printf("MV_CC_SetTriggerSource(%d) fail! nRet [%x]\n", trigger_source, nRet);
    return -1;
  }

  ROS_INFO("Finish all params set! Start grabbing...");
  nRet = MV_CC_StartGrabbing(handle);
  if (MV_OK != nRet) {
    printf("Start Grabbing fail.\n");
    return -1;
  }

  const uint32_t n_bag_threads = 4;
  std::vector<pthread_t> bag_threads;
  std::string bag_timestamp = std::to_string(static_cast<int>(ros::Time::now().toSec()));

  std::cout << "image_scale=" << image_scale << ", publish_step=" << publish_step << std::endl;

  if (bag_enabled) {
    for (int i = 0; i < n_bag_threads; ++i) {
      std::ostringstream oss;
      oss << std::setw(2) << std::setfill('0') << i + 1;

      pthread_t bagThreadID;
      nRet = pthread_create(&bagThreadID, NULL, BagWriterThread, static_cast<void *>(new BagThreadParams{
        pub_topic,
        bag_file_path,
        oss.str(),
        bag_timestamp,
      }));
      if (nRet != 0) {
        printf("bag thread create failed.ret = %d\n", nRet);
        exit(-1);
      }

      bag_threads.push_back(bagThreadID);
    }
  }

  pthread_t nThreadID;
  nRet = pthread_create(&nThreadID, NULL, WorkThread, handle);
  if (nRet != 0) {
    printf("thread create failed.ret = %d\n", nRet);
    return -1;
  }

  while (!exit_flag && ros::ok()) {
    ros::spinOnce();
    loop_rate.sleep();
  }
  
  if (nThreadID) {
    pthread_join(nThreadID, NULL);
    ROS_INFO_STREAM("Worker thread joined.");
  }

  if (bag_threads.size() > 0) {
    for (const pthread_t &i : bag_threads) {
      image_queue_cv.notify_all();
      pthread_join(i, NULL);
      ROS_INFO_STREAM("Bag thread joined.");
    }
  }

  nRet = MV_CC_StopGrabbing(handle);
  if (MV_OK != nRet) {
    printf("MV_CC_StopGrabbing fail! nRet [%x]\n", nRet);
    return -1;
  }

  nRet = MV_CC_CloseDevice(handle);
  if (MV_OK != nRet) {
    printf("MV_CC_CloseDevice fail! nRet [%x]\n", nRet);
    return -1;
  }

  nRet = MV_CC_DestroyHandle(handle);
  if (MV_OK != nRet) {
    printf("MV_CC_DestroyHandle fail! nRet [%x]\n", nRet);
    return -1;
  }

  munmap(pointt, sizeof(time_stamp));

  return 0;
}