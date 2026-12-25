// Just enough of the Arduino API to run the sketch on a PC.
// Serial is stdin/stdout; PWM writes go to the file named by PWM_LOG.
#pragma once
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <poll.h>
#include <unistd.h>
using std::round;
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))

inline unsigned long millis() {
  using namespace std::chrono;
  static auto t0 = steady_clock::now();
  return duration_cast<milliseconds>(steady_clock::now() - t0).count();
}
inline void delay(unsigned long ms) { usleep(ms * 1000); }
inline long map(long x, long a, long b, long c, long d) { return (x - a) * (d - c) / (b - a) + c; }

struct String {
  std::string s;
  void trim() {
    size_t a = s.find_first_not_of(" \r\n\t"), b = s.find_last_not_of(" \r\n\t");
    s = a == std::string::npos ? "" : s.substr(a, b - a + 1);
  }
  int length() const { return s.size(); }
  int indexOf(char c, int from = 0) const {
    size_t p = s.find(c, from);
    return p == std::string::npos ? -1 : (int)p;
  }
  String substring(int a, int b) const { return String{s.substr(a, b - a)}; }
  float toFloat() const { return atof(s.c_str()); }
  char operator[](int i) const { return s[i]; }
};

struct SerialStub {
  void begin(long) {}
  bool available() {
    pollfd p{0, POLLIN, 0};
    return poll(&p, 1, 5) > 0;
  }
  String readStringUntil(char end) {
    String r;
    char c;
    while (true) {
      if (read(0, &c, 1) != 1) exit(0);  // the test closed the port
      if (c == end) return r;
      r.s += c;
    }
  }
  void println(const char *t) { printf("%s\r\n", t); fflush(stdout); }
};
inline SerialStub Serial;
