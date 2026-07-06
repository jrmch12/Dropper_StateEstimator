/**
 * Stub: arduino_freertos.h
 * Desktop/MEX replacement for the Arduino + FreeRTOS platform header.
 * Provides only the types used by DropperOS sensor data structs.
 */
#pragma once

#include <cstdint>
#include <cstring>
#include <string>
#include <sstream>
#include <iomanip>

#ifndef ARDUINO

class String {
public:
    String() = default;
    String(const char* s) : _s(s ? s : "") {}
    String(double v, int prec = 2) {
        std::ostringstream os;
        os << std::fixed << std::setprecision(prec) << v;
        _s = os.str();
    }
    String(int v)      : _s(std::to_string(v)) {}
    String(unsigned v)  : _s(std::to_string(v)) {}

    String operator+(const String& rhs) const { return String((_s + rhs._s).c_str()); }
    String& operator+=(const String& rhs) { _s += rhs._s; return *this; }
    const char* c_str() const { return _s.c_str(); }

    // Allow: "literal" + String(...) via implicit const char* → String conversion
    friend String operator+(const char* lhs, const String& rhs) {
        return String((std::string(lhs) + rhs._s).c_str());
    }

private:
    std::string _s;
};

#endif // ARDUINO
