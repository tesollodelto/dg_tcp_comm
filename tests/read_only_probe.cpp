// Copyright 2026 TESOLLO
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the TESOLLO nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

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
