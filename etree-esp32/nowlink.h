// ESP-NOW link between the ESP32 / ESP32-C3 / ESP32-S3 parts of one design (GPL-2.0-or-later, see main.cpp).
#pragma once
#include <stddef.h>
#include <stdint.h>

bool nowlinkOpen(int port, void (*log)(const char* fmt, ...));
void nowlinkSend(const uint8_t* frame, size_t len);
size_t nowlinkReceive(uint8_t* frame, size_t size);      // one frame, 0 = none waiting (never blocks)
