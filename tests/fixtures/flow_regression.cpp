// Image-only regression; synthetic fixtures never count as runtime flight evidence.
#include <opencv2/opencv.hpp>
#include "flow_opencv.hpp"
#include <iostream>
int main(int argc,char**argv) {
 int mode=std::stoi(argv[1]);cv::Mat image(100,100,CV_8UC1);
 cv::RNG random(71);random.fill(image,cv::RNG::UNIFORM,0,255);
 cv::GaussianBlur(image,image,cv::Size(3,3),.6);
 OpticalFlowOpenCV flow(60,60,50,100,100);
 for(int i=1;i<=20;++i){
  cv::Mat frame;
  if(mode==0)frame=image.clone();
  else if(mode==1)frame=cv::Mat::zeros(image.size(),image.type());
  else {cv::Mat affine=(cv::Mat_<double>(2,3)<<1,0,.2*i,0,1,.15*i);cv::warpAffine(image,frame,affine,image.size());}
  int dt=20000;float x=0,y=0;int q=flow.calcFlow(frame.data,i*20000,dt,x,y);
  std::cout<<q<<" "<<dt<<" "<<x<<" "<<y<<"\n";
 }
}
