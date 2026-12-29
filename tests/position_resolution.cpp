#include "delto_tcp_comm/delto_developer_TCP.hpp"
#include <cmath>
#include <stdexcept>
int main() {
  using namespace DeltoTCP;
  const auto dg3fm=static_cast<uint16_t>(ModelType::DG3F_M);
  auto check=[](double actual,double degrees) {
    if(std::abs(actual-degrees*M_PI/180)>1e-12) throw std::runtime_error("Angle scale regression");
  };
  check(600*PositionRadiansPerCount(dg3fm,3),60);
  check(6000*PositionRadiansPerCount(dg3fm,4),60);
  check(-7000*PositionRadiansPerCount(dg3fm,4),-70);
  check(100*PositionRadiansPerCount(dg3fm,5),1);
  check(100*PositionRadiansPerCount(dg3fm,0),10);
  for(auto m:{ModelType::DG5F_L_S,ModelType::DG5F_R_S,ModelType::DG5F_L_S15,ModelType::DG5F_R_S15})
    check(6000*PositionRadiansPerCount(static_cast<uint16_t>(m),3),60);
}
