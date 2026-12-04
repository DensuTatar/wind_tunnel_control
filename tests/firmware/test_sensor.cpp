#include "sensors.h"
#include <cassert>
#include <cmath>
static uint32_t mv;
uint32_t analogReadMilliVolts(int pin) { assert(pin == 34); return mv; }
int main() {
    mv=430; assert(readAirSpeed()==0.0f);
    mv=532; assert(readAirSpeed()<0.001f);
    for (float v : {1.0f, 10.0f, 20.0f}) {
        mv=static_cast<uint32_t>(std::lround(1000*FS7_U0_V*std::sqrt(1+FS7_K*std::pow(v,FS7_N))/3));
        assert(std::fabs(readAirSpeed()-v)<0.08f);
    }
    float v,p,t; readAll(v,p,t); assert(std::isfinite(v) && std::isnan(p) && std::isnan(t));
}
