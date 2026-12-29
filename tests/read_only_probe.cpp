// Sends only GET_VERSION and GET_DATA. No duty, gain, GPIO or offset commands.
#include "delto_tcp_comm/delto_developer_TCP.hpp"
#include <algorithm>
#include <chrono>
#include <iostream>
#include <thread>
int main(int argc, char** argv) {
  if(argc!=4) { std::cerr<<"Usage: read_only_probe IP PORT SAMPLE_COUNT\n";return 2; }
  try {
    DeltoTCP::Communication comm(argv[1],std::stoi(argv[2]),0x3F02,false,false);
    auto start=std::chrono::steady_clock::now();comm.Connect();
    std::cout<<"handshake_ms="<<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count()<<'\n';
    std::vector<double> times;
    int count=std::stoi(argv[3]);
    for(int i=0;i<count;++i) {
      auto t=std::chrono::steady_clock::now();auto data=comm.GetData();
      times.push_back(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count());
      if(i==0) { std::cout<<"joint_degrees=";for(double q:data.joint)std::cout<<q*180/M_PI<<' ';std::cout<<'\n'; }
      std::this_thread::sleep_until(t+std::chrono::milliseconds(2));
    }
    if(!times.empty()) {
      std::sort(times.begin(),times.end());
      std::cout<<"samples="<<times.size()<<" receive_ms_median="<<times[times.size()/2]<<" p99="<<times[std::min(times.size()-1,times.size()*99/100)]<<" max="<<times.back()<<'\n';
    }
  } catch(const std::exception& e) { std::cerr<<e.what()<<'\n';return 1; }
}
