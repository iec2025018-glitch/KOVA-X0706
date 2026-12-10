#pragma once
class IntervalTimer
{
public:
  bool begin(void (*fn)(), float us);
  void priority(unsigned char p);
  void end();
};
