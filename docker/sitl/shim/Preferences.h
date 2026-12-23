// Non-volatile storage (NVS) of the ESP32, kept in memory. As on the real chip, a key
// longer than 15 characters is refused by put*() and get*() returns the default value.
#pragma once
#include <Arduino.h>

class Preferences {
public:
    bool begin(const char* ns, bool readOnly = false);
    void end() {}
    size_t putBool(const char* k, bool v) { return put(k, 'b', &v, sizeof v); }
    size_t putInt(const char* k, int32_t v) { return put(k, 'i', &v, sizeof v); }
    size_t putFloat(const char* k, float v) { return put(k, 'f', &v, sizeof v); }
    size_t putBytes(const char* k, const void* p, size_t n) { return put(k, 'y', p, n); }
    size_t putString(const char* k, const String& v) { return put(k, 's', v.c_str(), v.length() + 1); }
    bool getBool(const char* k, bool d = false) { get(k, 'b', &d, sizeof d); return d; }
    int32_t getInt(const char* k, int32_t d = 0) { get(k, 'i', &d, sizeof d); return d; }
    float getFloat(const char* k, float d = NAN) { get(k, 'f', &d, sizeof d); return d; }
    size_t getBytesLength(const char* k);
    size_t getBytes(const char* k, void* p, size_t n) { return get(k, 'y', p, n) ? n : 0; }
    String getString(const char* k, const char* d = "");
private:
    size_t put(const char* k, char type, const void* p, size_t n);
    bool get(const char* k, char type, void* p, size_t n);
};
