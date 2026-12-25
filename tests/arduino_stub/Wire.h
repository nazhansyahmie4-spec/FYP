#pragma once
struct WireStub {
  void begin(int, int) {}
  void setClock(long) {}
  void beginTransmission(int) {}
  int endTransmission() { return 0; }
};
inline WireStub Wire;
