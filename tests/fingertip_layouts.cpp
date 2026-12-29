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

// Replies of firmware 3 and 4 with every sensor, served to the real client over
// a local socket.
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "delto_tcp_comm/delto_developer_TCP.hpp"

using Bytes = std::vector<uint8_t>;
using DeltoTCP::SensorType;

namespace {

void check(bool ok, const std::string& what) {
  if (!ok) {
    std::cerr << "FAILED: " << what << std::endl;
    std::exit(1);
  }
}
bool near(double a, double b) { return std::abs(a - b) < 1e-6; }

void put16(Bytes& out, int v) {
  out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
  out.push_back(static_cast<uint8_t>(v & 0xFF));
}
Bytes unhex(const std::string& text) {
  Bytes out;
  std::string digits;
  for (char c : text) {
    if (std::isxdigit(static_cast<unsigned char>(c))) digits += c;
  }
  for (std::size_t i = 0; i < digits.size(); i += 2) {
    out.push_back(static_cast<uint8_t>(std::stoi(digits.substr(i, 2), nullptr, 16)));
  }
  return out;
}
Bytes frame(uint8_t command, const Bytes& body) {
  Bytes out;
  put16(out, static_cast<int>(body.size()) + 3);
  out.push_back(command);
  out.insert(out.end(), body.begin(), body.end());
  return out;
}

// Answers GET_VERSION and GET_DATA, keeps every request.
class Gripper {
 public:
  Gripper(Bytes version, Bytes data) : version_(std::move(version)), data_(std::move(data)) {
    listener_ = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t len = sizeof(addr);
    check(::bind(listener_, reinterpret_cast<sockaddr*>(&addr), len) == 0 &&
          ::listen(listener_, 1) == 0 &&
          ::getsockname(listener_, reinterpret_cast<sockaddr*>(&addr), &len) == 0, "listen");
    port = ntohs(addr.sin_port);
    thread_ = std::thread([this] { serve(); });
  }
  ~Gripper() {
    if (thread_.joinable()) thread_.join();
    ::close(listener_);
  }
  // Requests received. Call after the client has disconnected.
  const std::vector<Bytes>& requests() {
    thread_.join();
    return requests_;
  }
  int port = 0;

 private:
  void serve() {
    const int client = ::accept(listener_, nullptr, nullptr);
    while (true) {
      Bytes request(2);
      if (::recv(client, request.data(), 2, MSG_WAITALL) != 2) break;
      const int length = request[0] << 8 | request[1];
      request.resize(length);
      if (::recv(client, request.data() + 2, length - 2, MSG_WAITALL) != length - 2) break;
      requests_.push_back(request);
      const Bytes* reply = request[2] == 0x08 ? &version_ : request[2] == 0x01 ? &data_ : nullptr;
      if (reply) {
        const auto size = static_cast<ssize_t>(reply->size());
        check(::send(client, reply->data(), reply->size(), 0) == size, "send");
      }
    }
    ::close(client);
  }
  Bytes version_, data_;
  int listener_ = -1;
  std::thread thread_;
  std::vector<Bytes> requests_;
};

Bytes version(int model, int major, int minor, SensorType sensor, int length = 136) {
  Bytes body;
  put16(body, model);
  for (int v : {major, minor, static_cast<int>(sensor), 0xFF}) {
    body.push_back(static_cast<uint8_t>(v));
  }
  body.resize(length - 3);
  return frame(0x08, body);
}

// Motor k reads k + 1 counts. Sensor byte i of finger f is 40 f + i (mod 256).
// Contact axis a of finger f is -(100 f + a) - 1.
Bytes data(int motors, int fingers, int sensor_bytes, bool contacts, bool io, int error,
           int extra = 0) {
  Bytes body;
  for (int k = 0; k < motors; k++) {
    body.push_back(static_cast<uint8_t>(k + 1));
    put16(body, k + 1);
    body.insert(body.end(), {0, 7, 1, 0x2C, 0xFF});  // 7 mA, 30.0 C, -1 rpm
  }
  for (int f = 0; f < fingers; f++) {
    for (int i = 0; i < sensor_bytes; i++) body.push_back(static_cast<uint8_t>(40 * f + i));
  }
  for (int f = 0; f < fingers && contacts; f++) {
    for (int a = 0; a < 3; a++) put16(body, -(100 * f + a) - 1);
  }
  body.insert(body.end(), extra, 0xEE);
  if (io) body.insert(body.end(), {1, 0, 1, 1});
  put16(body, error);
  return frame(0x01, body);
}

int byte(int finger, int i) { return (40 * finger + i) & 0xFF; }
int word(int finger, int i) {
  return static_cast<int16_t>(byte(finger, 2 * i) << 8 | byte(finger, 2 * i + 1));
}

void checkMotorsAndTail(const DeltoTCP::DeltoReceivedData& d, int motors, double degrees_per_count,
                        int error, const std::string& what) {
  check(static_cast<int>(d.joint.size()) == motors, what + ": motor count");
  for (int k = 0; k < motors; k++) {
    check(near(d.joint[k], (k + 1) * degrees_per_count * M_PI / 180), what + ": position");
    check(near(d.current[k], 7) && near(d.temperature[k], 30), what + ": current, temperature");
    check(near(d.velocity[k], -M_PI / 30), what + ": velocity");
  }
  check(d.error_code == error, what + ": error code");
  if (!d.gpio.empty()) {
    check(d.gpio == std::vector<bool>({true, false, true, true}), what + ": GPIO");
  }
}

// `all` holds `cells` values of every finger; the last one is compared.
template <typename Cell>
void checkCells(const std::vector<std::vector<Cell>>& all, int fingers, int finger,
                std::size_t cells, int last, const std::string& what) {
  check(static_cast<int>(all.size()) == fingers && all[finger].size() == cells, what + ": size");
  check(all[finger].back() == static_cast<Cell>(last), what + ": last cell");
}

void checkSensors(const DeltoTCP::DeltoReceivedData& d, SensorType sensor, int fingers,
                  const std::string& what) {
  for (int f = 0; f < fingers; f++) {
    switch (sensor) {
      case SensorType::TACTILE_M:
        checkCells(d.tactile_m, fingers, f, 15, byte(f, 14), what);
        break;
      case SensorType::TACTILE_S:
        checkCells(d.tactile_s, fingers, f, 18, word(f, 17), what);
        break;
      case SensorType::TACTILE_M_HIGH:
        checkCells(d.tactile_m_high, fingers, f, 96, word(f, 95), what);
        break;
      case SensorType::TACTILE_M_3D: {
        const auto& v = d.tactile_m_3d.at(f);
        check(static_cast<int>(d.tactile_m_3d.size()) == fingers && v.size() == 159, what);
        const auto x = [f](int i) { return static_cast<int8_t>(byte(f, i)); };
        check(near(std::round(v[0] * 10), x(0)), what + ": total x");
        check(near(std::round(v[156] * 50), x(156)), what + ": cell x");
        check(near(std::round(v[158] * 50), byte(f, 158)), what + ": cell z is unsigned");
        break;
      }
      case SensorType::TACTILE_M_TYPE2:
        checkCells(d.tactile_m_type2, fingers, f, 19, word(f, 18), what);
        break;
      default:
        check(static_cast<int>(d.fingertip_sensor.size()) == 6 * fingers, what);
        check(near(d.fingertip_sensor[6 * f + 2], word(f, 2) * 0.1), what + ": force");
        check(near(d.fingertip_sensor[6 * f + 5], word(f, 5) * 0.001), what + ": torque");
    }
  }
}

void checkContacts(const DeltoTCP::DeltoReceivedData& d, int fingers, const std::string& what) {
  check(static_cast<int>(d.fingertip_position.size()) == 3 * fingers, what + ": contact count");
  for (int f = 0; f < fingers; f++) {
    for (int a = 0; a < 3; a++) {
      check(near(d.fingertip_position[3 * f + a], -(100 * f + a) - 1), what + ": contact");
    }
  }
}

const std::vector<std::pair<SensorType, int>> SENSORS = {
  {SensorType::FT_6AXIS, 12}, {SensorType::FT_3AXIS, 12}, {SensorType::TACTILE_M, 15},
  {SensorType::FT_6AXIS_S, 12}, {SensorType::TACTILE_S, 36}, {SensorType::TACTILE_M_HIGH, 192},
  {SensorType::TACTILE_M_3D, 159}, {SensorType::TACTILE_M_TYPE2, 38}};

void firmware4() {
  for (const auto& [sensor, bytes] : SENSORS) {
    for (bool contacts : {false, true}) {
      for (bool io : {false, true}) {
        const std::string what = "sensor " + std::to_string(static_cast<int>(sensor)) +
                                 (contacts ? " with contacts" : "") + (io ? " with GPIO" : "");
        Gripper gripper(version(0x5F12, 4, 0, sensor), data(20, 5, bytes, contacts, io, 412));
        DeltoTCP::Communication client("127.0.0.1", gripper.port, 0x5F12, true, io);
        client.Connect();
        const auto d = client.GetData();
        checkMotorsAndTail(d, 20, 0.01, 412, what);
        checkSensors(d, sensor, 5, what);
        if (contacts) {
          checkContacts(d, 5, what);
        } else {
          check(d.fingertip_position.empty(), what + ": no contacts");
        }
      }
    }
  }
}

// Extra bytes must not end up in the error code or the GPIO states.
void unexpectedSections() {
  for (bool sensor : {false, true}) {
    for (int extra : {5, 30}) {
      const std::string what = std::string("sensor data ") + (sensor ? "" : "not ") + "wanted, " +
                               std::to_string(extra) + " odd bytes";
      Gripper gripper(version(0x3F02, 4, 0, SensorType::FT_6AXIS),
                      data(12, 3, sensor ? 12 : 0, false, true, 405, extra));
      DeltoTCP::Communication client("127.0.0.1", gripper.port, 0x3F02, sensor, true);
      client.Connect();
      const auto d = client.GetData();
      checkMotorsAndTail(d, 12, 0.01, 405, what);
      check(d.fingertip_sensor.empty() && d.fingertip_position.empty(), what);
    }
  }
}

void firmware3() {
  for (bool trailer : {false, true}) {
    const std::string what = trailer ? "firmware 3 with trailer" : "firmware 3";
    Gripper gripper(version(0x3F02, 3, 2, SensorType::FT_6AXIS, 9),
                    data(12, 3, 12, trailer, true, 405));
    DeltoTCP::Communication client("127.0.0.1", gripper.port, 0x3F02, true, true);
    client.SetFingertipTrailer(trailer);
    client.Connect();
    const auto d = client.GetData();
    checkMotorsAndTail(d, 12, 0.1, 405, what);
    checkSensors(d, SensorType::FT_6AXIS, 3, what);
    if (trailer) checkContacts(d, 3, what);
    client.SetContactMode(true);  // not a firmware 3 command: must not be sent
    client.Disconnect();
    check(gripper.requests().size() == 2, what + ": requests");
  }
}

void contactModeCommand() {
  Gripper gripper(version(0x3F02, 4, 0, SensorType::FT_6AXIS),
                  data(12, 3, 12, true, false, 0));
  DeltoTCP::Communication client("127.0.0.1", gripper.port, 0x3F02, true, false);
  client.Connect();
  client.SetContactMode(true, {500, 400, 300, 200, -1});
  client.Disconnect();
  const Bytes want = unhex("00180c01 01f40190012c00c8ffff 000a000a000a000a000a");
  check(gripper.requests().back() == want, "contact mode frame");
}

}  // namespace

int main() {
  firmware4();
  unexpectedSections();
  firmware3();
  contactModeCommand();
  std::cout << "All fingertip data passed" << std::endl;
}
