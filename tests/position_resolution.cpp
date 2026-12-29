#include "delto_tcp_comm/delto_developer_TCP.hpp"
#include <cmath>
#include <stdexcept>
int main() {
  using namespace DeltoTCP;
  const auto dg3fm=static_cast<uint16_t>(ModelType::DG3F_M);
  auto check=[](double actual,double degrees) {
    if(std::abs(actual-degrees*M_PI/180)>1e-12) throw std::runtime_error("Angle scale regression");
  };
  check(600*PositionRadiansPerCount(dg3fm),60);
  check(-700*PositionRadiansPerCount(dg3fm),-70);
  for(auto m:{ModelType::DG5F_L_S,ModelType::DG5F_R_S,ModelType::DG5F_L_S15,ModelType::DG5F_R_S15})
    check(6000*PositionRadiansPerCount(static_cast<uint16_t>(m)),60);
}
